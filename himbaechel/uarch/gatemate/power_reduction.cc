/*
 *  nextpnr -- Next Generation Place and Route
 *
 *  Copyright (C) 2026  The Project Peppercorn Authors.
 *
 *  Permission to use, copy, modify, and/or distribute this software for any
 *  purpose with or without fee is hereby granted, provided that the above
 *  copyright notice and this permission notice appear in all copies.
 *
 *  THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 *  WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 *  MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 *  ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 *  WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 *  ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 *  OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 *
 */

#include <algorithm>
#include <boost/algorithm/string.hpp>
#include <deque>

#include "config.h"
#include "gatemate.h"
#include "log.h"

#define HIMBAECHEL_CONSTIDS "uarch/gatemate/constids.inc"
#include "himbaechel_constids.h"

NEXTPNR_NAMESPACE_BEGIN

/*
 * An unused routing mux still passes whatever its default input carries. If that toggles, the
 * activity spreads into unused fabric. This pass switches every unused switch box mux (Y1..Y4,
 * YDIAG), input mux (IM) and output mux (OM) to an input that never toggles ("quiet"). Only unused
 * resources are configured, so the function of the design does not change.
 *
 * Quiet sources:
 *  - unused CPE outputs that show the flip-flop/latch path (C_O = 0, no RAM input) of a CPE without
 *    any flip-flop/latch in use: clock and enable are 0 and set/reset are asserted. The other half
 *    of such a CPE may be used for combinational logic.
 *  - long lines whose SB_DRIVE (NAND2 of config bit and input) is off.
 *
 * Each mux input is traced back through fixed connections to a quiet source, another mux or
 * anything else.
 */

namespace {

enum class MuxType : uint8_t
{
    NONE,
    SB,         // switch box Y1..Y4
    SB_YDIAG,   // switch box YDIAG
    IM,         // CPE input mux
    OM,         // CPE output mux (planes 9..12)
    EDGE_CLOCK, // global clock selection for the CP lines at the left and bottom edge
    SB_DRIVE,   // long line driver, only used as quiet source
};

struct Mux
{
    WireId dst;
    MuxType type = MuxType::NONE;
    bool used = false; // carries a net, never touched
    PipId selected;    // selected input once quiet
    std::vector<PipId> pips;

    bool is_quiet() const { return selected != PipId(); }
};

// Origin of the signal on a mux input
struct Origin
{
    enum Type : uint8_t
    {
        OTHER, // may toggle
        QUIET, // quiet source
        MUX,   // output of another mux
    } type = OTHER;
    int mux = -1;
};

struct PowerReducer
{
    Context *ctx;
    const GateMateImpl *uarch;
    const ChipConfig &cc;
    PowerReductionResult result;

    std::vector<Mux> muxes;
    dict<WireId, int> mux_of_wire;
    dict<WireId, std::vector<PipId>> drive_pips; // long line -> SB_DRIVE pips driving it
    dict<WireId, int> quiet_sources;             // quiet source wire -> die
    dict<IdString, MuxType> mux_types;
    std::vector<std::vector<Origin>> origins; // origin of each input of undecided muxes
    std::vector<std::vector<int>> dependents; // mux -> undecided muxes it feeds
    std::deque<int> queue;                    // muxes that just became quiet
    int latches = 0;

    PowerReducer(Context *ctx, const GateMateImpl *uarch, const ChipConfig &cc) : ctx(ctx), uarch(uarch), cc(cc) {}

    int die_of(int tile) const { return uarch->tile_extra_data(tile)->die; }
    int pip_value(PipId pip) const { return uarch->pip_extra_data(pip)->value; }

    const TileConfig *tile_config(int tile) const
    {
        const auto *ti = uarch->tile_extra_data(tile);
        auto it = cc.tiles.find(CfgLoc{ti->die, ti->bit_x, ti->bit_y});
        return it == cc.tiles.end() ? nullptr : &it->second;
    }

    // Is this configuration word set, and does it contain at least one bit set to 1?
    bool cpe_word_set(const TileConfig *tc, int prim_id, const char *name) const
    {
        if (!tc) {
            return false;
        }
        auto it = tc->added.find(stringf("CPE%d.%s", prim_id, name));
        if (it == tc->added.end()) {
            return false;
        }
        const auto &bits = it->second;
        return std::find(bits.begin(), bits.end(), true) != bits.end();
    }

    // CPE has configuration, a placed cell or a net on one of its pins
    bool cpe_used(int tile) const
    {
        const TileConfig *tc = tile_config(tile);
        if (tc) {
            std::string prefix = stringf("CPE%d.", uarch->tile_extra_data(tile)->prim_id);
            auto it = tc->added.lower_bound(prefix);
            if (it != tc->added.end() && boost::starts_with(it->first, prefix)) {
                return true;
            }
        }
        int x;
        int y;
        tile_xy(ctx->chip_info, tile, x, y);
        for (auto bel : ctx->getBelsByTile(x, y)) {
            if (ctx->getBoundBelCell(bel)) {
                return true;
            }
            for (auto pin : ctx->getBelPins(bel)) {
                WireId wire = ctx->getBelPinWire(bel, pin);
                if (wire != WireId() && ctx->getBoundWireNet(wire)) {
                    return true;
                }
            }
        }
        return false;
    }

    MuxType mux_type_of(IdString name)
    {
        auto it = mux_types.find(name);
        if (it != mux_types.end()) {
            return it->second;
        }
        const std::string &s = name.str(ctx);
        MuxType k = MuxType::NONE;
        if (boost::starts_with(s, "SB_DRIVE.")) {
            k = MuxType::SB_DRIVE;
        } else if (boost::starts_with(s, "SB_BIG.") || boost::starts_with(s, "SB_SML.")) {
            k = boost::ends_with(s, ".YDIAG") ? MuxType::SB_YDIAG : MuxType::SB;
        } else if (boost::starts_with(s, "IM.")) {
            k = MuxType::IM;
        } else if (boost::starts_with(s, "OM.")) {
            k = MuxType::OM;
        } else if (boost::starts_with(s, "LES.CLOCK_SEL") || boost::starts_with(s, "BES.CLOCK_SEL")) {
            k = MuxType::EDGE_CLOCK;
        }
        mux_types[name] = k;
        return k;
    }

    bool is_configurable_mux(PipId pip) const
    {
        const auto &ed = *uarch->pip_extra_data(pip);
        return ed.type == PipExtra::PIP_EXTRA_MUX && (ed.flags & MUX_VISIBLE);
    }

    bool has_bel_output(WireId wire) const
    {
        for (auto bp : ctx->getWireBelPins(wire)) {
            if (ctx->getBelPinType(bp.bel, bp.pin) == PORT_OUT) {
                return true;
            }
        }
        return false;
    }

    bool is_driven(WireId wire) const
    {
        auto uphill = ctx->getPipsUphill(wire);
        return uphill.begin() != uphill.end() || has_bel_output(wire);
    }

    void collect()
    {
        for (auto pip : ctx->getPips()) {
            const auto &ed = *uarch->pip_extra_data(pip);
            if (ed.type != PipExtra::PIP_EXTRA_MUX || !(ed.flags & MUX_VISIBLE) || (ed.flags & MUX_CONFIG)) {
                continue;
            }
            MuxType k = mux_type_of(IdString(ed.name));
            if (k == MuxType::NONE) {
                continue;
            }
            WireId dst = ctx->getPipDstWire(pip);
            if (k == MuxType::SB_DRIVE) {
                drive_pips[dst].push_back(pip);
                continue;
            }
            auto it = mux_of_wire.find(dst);
            if (it == mux_of_wire.end()) {
                it = mux_of_wire.emplace(dst, int(muxes.size())).first;
                muxes.emplace_back();
                muxes.back().dst = dst;
                muxes.back().type = k;
            }
            muxes[it->second].pips.push_back(pip);
        }

        for (auto &m : muxes) {
            m.used = ctx->getBoundWireNet(m.dst) != nullptr;
            for (auto pip : m.pips) {
                if (ctx->getBoundPipNet(pip)) {
                    m.used = true;
                }
            }
        }
    }

    void find_quiet_cpe_outputs()
    {
        for (auto bel : ctx->getBels()) {
            IdString type = ctx->getBelType(bel);
            if (type != id_CPE_RAMIO_L && type != id_CPE_RAMIO_U) {
                continue;
            }
            WireId wire = ctx->getBelPinWire(bel, id_OUT);
            if (wire == WireId() || ctx->getBoundWireNet(wire)) {
                continue;
            }
            const TileConfig *tc = tile_config(bel.tile);
            int id = uarch->tile_extra_data(bel.tile)->prim_id;
            bool lower = type == id_CPE_RAMIO_L;
            if (cpe_word_set(tc, id, lower ? "C_O1" : "C_O2") ||
                cpe_word_set(tc, id, lower ? "C_RAM_I1" : "C_RAM_I2")) {
                continue;
            }
            if (cpe_word_set(tc, id, "C_CPE_CLK") || cpe_word_set(tc, id, "C_CPE_EN") ||
                cpe_word_set(tc, id, "C_CPE_RES") || cpe_word_set(tc, id, "C_CPE_SET")) {
                continue;
            }
            quiet_sources[wire] = die_of(bel.tile);
        }
    }

    void find_quiet_long_lines()
    {
        for (auto &entry : drive_pips) {
            if (ctx->getBoundWireNet(entry.first))
                continue;
            // The driver is on if any pip sharing its configuration word is used
            bool driver_on = false;
            for (auto pip : entry.second) {
                IdString word(uarch->pip_extra_data(pip)->name);
                for (auto downhill_pip : ctx->getPipsDownhill(ctx->getPipSrcWire(pip))) {
                    if (IdString(uarch->pip_extra_data(downhill_pip)->name) == word &&
                        ctx->getBoundPipNet(downhill_pip)) {
                        driver_on = true;
                    }
                }
            }
            if (!driver_on) {
                quiet_sources[entry.first] = die_of(entry.second.front().tile);
            }
        }
    }

    void find_quiet_clocks()
    {
        for (auto bel : ctx->getBels()) {
            if (ctx->getBelType(bel) != id_GLBOUT) {
                continue;
            }
            int die = die_of(bel.tile);
            auto config = cc.configs.find(die);
            for (int i = 0; i < 4; i++) {
                WireId wire = ctx->getBelPinWire(bel, ctx->idf("GLB%d", i));
                if (ctx->getBoundWireNet(wire)) {
                    continue;
                }
                if (config != cc.configs.end()) {
                    auto it = config->second.added.find(stringf("GLBOUT.GLB%d_EN", i));
                    if (it != config->second.added.end() && it->second.front()) {
                        continue;
                    }
                }
                quiet_sources[wire] = die;
            }
        }
    }

    // The only pip that can drive this wire, or PipId() if there is none or more than one
    PipId single_driver(WireId wire) const
    {
        PipId driver;
        for (auto pip : ctx->getPipsUphill(wire)) {
            // For example, D0_IO -> D0 exists in every switch box, but D0_IO is only driven on the edge
            if (!is_driven(ctx->getPipSrcWire(pip))) {
                continue;
            }
            if (driver != PipId()) {
                return PipId();
            }
            driver = pip;
        }
        return driver;
    }

    // Follow a mux input backwards through fixed connections to where its signal comes from
    Origin resolve(PipId input) const
    {
        int die = die_of(input.tile);
        WireId wire = ctx->getPipSrcWire(input);
        for (int depth = 0; depth < 8; depth++) {
            if (ctx->getBoundWireNet(wire)) {
                return Origin{};
            }
            auto mux_it = mux_of_wire.find(wire);
            if (mux_it != mux_of_wire.end()) {
                const Mux &m = muxes[mux_it->second];
                if (m.used || die_of(m.pips.front().tile) != die) {
                    return Origin{};
                }
                return Origin{Origin::MUX, mux_it->second};
            }
            auto quiet_it = quiet_sources.find(wire);
            if (quiet_it != quiet_sources.end()) {
                return quiet_it->second == die ? Origin{Origin::QUIET, -1} : Origin{};
            }
            // Continue only through a single driven fixed connection
            PipId driver = single_driver(wire);
            if (driver == PipId() || is_configurable_mux(driver) || has_bel_output(wire) ||
                die_of(driver.tile) != die) {
                return Origin{};
            }
            wire = ctx->getPipSrcWire(driver);
        }
        return Origin{};
    }

    // Step 1: checks if the default input (value 0) is already quiet
    // The default inputs form no loops (IM and YDIAG -> Y1..Y4 -> OM -> CPE)
    bool quiet_by_default(int idx)
    {
        Mux &m = muxes[idx];
        if (m.used) {
            return false;
        }
        if (m.is_quiet()) {
            return true;
        }
        for (auto pip : m.pips) {
            if (pip_value(pip) != 0) {
                continue;
            }
            Origin o = resolve(pip);
            if (o.type == Origin::QUIET || (o.type == Origin::MUX && quiet_by_default(o.mux))) {
                m.selected = pip;
            }
            break;
        }
        return m.is_quiet();
    }

    void select(int idx, int input)
    {
        muxes[idx].selected = muxes[idx].pips[input];
        queue.push_back(idx);
    }

    // Select the quiet input with the lowest value (shortest connection), if any
    void try_assign(int idx)
    {
        const Mux &m = muxes[idx];
        int best = -1;
        for (int i = 0; i < int(m.pips.size()); i++) {
            const Origin &r = origins[idx][i];
            bool quiet = r.type == Origin::QUIET || (r.type == Origin::MUX && muxes[r.mux].is_quiet());
            if (quiet && (best == -1 || pip_value(m.pips[i]) < pip_value(m.pips[best]))) {
                best = i;
            }
        }
        if (best != -1) {
            select(idx, best);
        }
    }

    void propagate_queue()
    {
        while (!queue.empty()) {
            int idx = queue.front();
            queue.pop_front();
            for (int d : dependents[idx]) {
                if (!muxes[d].is_quiet()) {
                    try_assign(d);
                }
            }
        }
    }

    // Step 2: the remaining muxes take any quiet input until nothing changes
    void propagate()
    {
        origins.resize(muxes.size());
        dependents.resize(muxes.size());
        std::vector<int> undecided;
        for (int idx = 0; idx < int(muxes.size()); idx++) {
            const Mux &m = muxes[idx];
            if (m.used || m.is_quiet()) {
                continue;
            }
            undecided.push_back(idx);
            for (auto pip : m.pips) {
                Origin r = resolve(pip);
                origins[idx].push_back(r);
                if (r.type == Origin::MUX && !muxes[r.mux].is_quiet()) {
                    dependents[r.mux].push_back(idx);
                }
            }
        }
        for (int idx : undecided) {
            if (!muxes[idx].is_quiet()) {
                try_assign(idx);
            }
        }
        propagate_queue();
    }

    // Step 3: latch loop YDIAG <-> Yd in switch boxes that could not reach a quiet input
    void build_latches()
    {
        for (int g = 0; g < int(muxes.size()); g++) {
            const Mux &ydiag = muxes[g];
            if (ydiag.type != MuxType::SB_YDIAG || ydiag.used || ydiag.is_quiet()) {
                continue;
            }
            int best_fwd = -1;
            int best_back = -1;
            for (int i = 0; i < int(ydiag.pips.size()); i++) {
                const Origin &r = origins[g][i];
                if (r.type != Origin::MUX || muxes[r.mux].type != MuxType::SB || muxes[r.mux].is_quiet()) {
                    continue;
                }
                for (int j = 0; j < int(muxes[r.mux].pips.size()); j++) {
                    const Origin &back = origins[r.mux][j];
                    if (back.type == Origin::MUX && back.mux == g &&
                        (best_fwd == -1 || pip_value(ydiag.pips[i]) < pip_value(ydiag.pips[best_fwd]))) {
                        best_fwd = i;
                        best_back = j;
                    }
                }
            }
            if (best_fwd == -1) {
                continue;
            }
            int d = origins[g][best_fwd].mux;
            select(g, best_fwd);
            select(d, best_back);
            latches++;
            propagate_queue();
        }
    }

    void collect_result()
    {
        for (auto &m : muxes) {
            if (m.is_quiet() && pip_value(m.selected) != 0) {
                result.pips.push_back(m.selected);
            }
        }
    }

    // CPE_CPLINES bels whose CP line inputs are driven by the given output wire
    std::vector<BelId> cp_sinks(WireId wire) const
    {
        std::vector<WireId> wires{wire};
        for (auto pip : ctx->getPipsDownhill(wire)) {
            if (!is_configurable_mux(pip)) {
                wires.push_back(ctx->getPipDstWire(pip));
            }
        }
        std::vector<BelId> sinks;
        for (auto w : wires) {
            for (auto bp : ctx->getWireBelPins(w)) {
                if (ctx->getBelType(bp.bel) == id_CPE_CPLINES && ctx->getBelPinType(bp.bel, bp.pin) == PORT_IN) {
                    sinks.push_back(bp.bel);
                }
            }
        }
        return sinks;
    }

    // An unused CPE passes its carry and propagation (CP) line inputs on, so activity of a used CPE
    // runs along the whole row or column behind it.
    // Every unused CPE fed by a used one takes its CP outputs from its own constant values instead.
    void block_cp_lines()
    {
        std::vector<BelId> used;
        pool<int> candidates;
        for (auto bel : ctx->getBels()) {
            if (ctx->getBelType(bel) != id_CPE_CPLINES) {
                continue;
            }
            if (cpe_used(bel.tile)) {
                used.push_back(bel);
            } else {
                candidates.insert(bel.tile);
            }
        }
        for (auto bel : used) {
            for (auto pin : ctx->getBelPins(bel)) {
                const std::string &name = pin.str(ctx);
                if (!boost::starts_with(name, "COUT") && !boost::starts_with(name, "POUT")) {
                    continue;
                }
                for (auto sink : cp_sinks(ctx->getBelPinWire(bel, pin))) {
                    if (candidates.erase(sink.tile)) {
                        result.cp_block_tiles.push_back(sink.tile);
                    }
                }
            }
        }
    }

    void report()
    {
        static const char *names[] = {"", "switch box", "YDIAG", "input", "output", "edge clock"};
        for (int k = int(MuxType::SB); k <= int(MuxType::EDGE_CLOCK); k++) {
            int unused = 0;
            int quiet = 0;
            int written = 0;
            for (auto &m : muxes) {
                if (int(m.type) != k || m.used) {
                    continue;
                }
                unused++;
                quiet += m.is_quiet();
                written += m.is_quiet() && pip_value(m.selected) != 0;
            }
            log_info("    %7d of %7d unused %s muxes quiet, %d configured\n", quiet, unused, names[k], written);
        }
        log_info("    %d latch loops, %d CP line blocks\n", latches, int(result.cp_block_tiles.size()));
    }

    void run()
    {
        collect();
        find_quiet_cpe_outputs();
        find_quiet_long_lines();
        find_quiet_clocks();
        for (int idx = 0; idx < int(muxes.size()); idx++) {
            quiet_by_default(idx);
        }
        propagate();
        build_latches();
        collect_result();
        block_cp_lines();
        report();
    }
};

} // namespace

PowerReductionResult GateMateImpl::reduce_power(const ChipConfig &cc) const
{
    log_info("Running power reduction...\n");
    PowerReducer reducer(ctx, this, cc);
    reducer.run();
    return std::move(reducer.result);
}

NEXTPNR_NAMESPACE_END
