/******************************************************************************
 *                                                                            *
 * Copyright (C) 2022 MachineWare GmbH                                        *
 * All Rights Reserved                                                        *
 *                                                                            *
 * This work is licensed under the terms described in the LICENSE file found  *
 * in the root directory of this source tree.                                 *
 *                                                                            *
 ******************************************************************************/

#include "vcml/models/riscv/clint.h"

namespace vcml {
namespace riscv {

u64 clint::get_cycles() const {
    sc_time cycle = clock_cycle();
    if (cycle == SC_ZERO_TIME)
        return m_cycles;
    sc_time delta = sc_time_stamp() - m_time_reset;
    return m_cycles + delta.value() / cycle.value();
}

u32 clint::read_msip(size_t hart) {
    if (!irq_sw.exists(hart))
        return 0;

    return irq_sw[hart].read() ? 1u : 0u;
}

void clint::write_msip(u32 val, size_t hart) {
    if (!irq_sw.exists(hart))
        return;

    const u32 mask = 1u << 0;
    val &= mask;

    log_debug("%sing interrupt on hart %zu", val ? "sett" : "clear", hart);

    msip[hart] = val;
    irq_sw[hart].write(val != 0);
}

void clint::write_mtimecmp(u64 val, size_t hart) {
    if (!irq_timer.exists(hart))
        return;

    mtimecmp[hart] = val;
    update_timer();
}

u64 clint::read_mtime() {
    return get_cycles();
}

void clint::update_timer() {
    m_trigger.cancel();

    sc_time cycle = clock_cycle();
    u64 mtime = get_cycles();
    u64 next_delta = ~0ull;

    for (auto it : irq_timer) {
        auto hart = it.first;
        auto port = it.second;

        u64 mcomp = mtimecmp.get(hart);
        port->write(mtime >= mcomp);

        if (mtime >= mcomp)
            log_debug("triggering hart %zu timer interrupt", it.first);
        else if (mcomp != ~0ull)
            next_delta = min(next_delta, mcomp - mtime);
    }

    if (next_delta != ~0ull && cycle > SC_ZERO_TIME) {
        sc_time rem = sc_max_time() - sc_time_stamp();
        u64 max_cycles = rem.value() / cycle.value();
        if (next_delta <= max_cycles)
            m_trigger.notify(clock_cycles(next_delta));
    }
}

clint::clint(const sc_module_name& nm):
    peripheral(nm),
    m_cycles(0),
    m_time_reset(),
    m_trigger("triggerev"),
    msip("msip", 0x0000, 0),
    mtimecmp("mtimecmp", 0x4000, ~0ull),
    mtime("mtime", 0xbff8, 0),
    irq_sw("irq_sw"),
    irq_timer("irq_timer"),
    in("in") {
    msip.sync_always();
    msip.allow_read_write();
    msip.on_read(&clint::read_msip);
    msip.on_write(&clint::write_msip);

    mtimecmp.sync_on_write();
    mtimecmp.allow_read_write();
    mtimecmp.on_write(&clint::write_mtimecmp);

    mtime.sync_on_read();
    mtime.allow_read_only();
    mtime.on_read(&clint::read_mtime);

    SC_HAS_PROCESS(clint);
    SC_METHOD(update_timer);
    sensitive << m_trigger;
    dont_initialize();
}

clint::~clint() {
    // nothing to do
}

void clint::reset() {
    peripheral::reset();

    m_cycles = 0;
    m_time_reset = sc_time_stamp();
    m_trigger.cancel();

    for (auto& it : irq_sw)
        it.second->write(false);
    for (auto& it : irq_timer)
        it.second->write(false);
}

void clint::handle_clock_update(const clk_desc& oldclk,
                                const clk_desc& newclk) {
    if (oldclk.period > SC_ZERO_TIME && sc_time_stamp() > m_time_reset) {
        sc_time delta = sc_time_stamp() - m_time_reset;
        m_cycles += delta.value() / oldclk.period.value();
    }
    m_time_reset = sc_time_stamp();
    peripheral::handle_clock_update(clk_get_hz(oldclk), clk_get_hz(newclk));
    if (sc_core::sc_is_running())
        update_timer();
}

VCML_EXPORT_MODEL(vcml::riscv::clint, name, args) {
    return new clint(name);
}

} // namespace riscv
} // namespace vcml
