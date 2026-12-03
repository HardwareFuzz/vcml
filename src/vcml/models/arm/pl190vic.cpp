/******************************************************************************
 *                                                                            *
 * Copyright (C) 2022 MachineWare GmbH                                        *
 * All Rights Reserved                                                        *
 *                                                                            *
 * This work is licensed under the terms described in the LICENSE file found  *
 * in the root directory of this source tree.                                 *
 *                                                                            *
 ******************************************************************************/

#include "vcml/models/arm/pl190vic.h"

namespace vcml {
namespace arm {

void pl190vic::update() {
    risr = sint | m_ext_irq;    // update raw interrupt status
    fiqs = risr & inte & ints;  // update FIQ status
    irqs = risr & inte & ~ints; // update IRQ status

    for (auto irq : irq_out)
        irq.second->write(irqs != 0u);

    for (auto fiq : fiq_out)
        fiq.second->write(fiqs != 0u);

    bool found = false;
    for (unsigned int l = 0; l < vctrl.count(); l++) {
        if (vctrl[l] & VCTRL_ENABLED) {
            u32 source = vctrl[l] & VCTRL_SOURCE_M;
            u32 srcmsk = 1u << source;
            if (irqs & srcmsk) {
                addr = vaddr[l];
                found = true;
                break;
            }
        }
    }

    if (!found)
        addr = defa;
}

void pl190vic::write_ints(u32 val) {
    ints = val;
    update();
}

void pl190vic::write_inte(u32 val) {
    inte |= val; // set hardware interrupt
    update();
}

void pl190vic::write_iecr(u32 val) {
    inte &= ~val; // clear hardware interrupt
    update();
}

void pl190vic::write_sint(u32 val) {
    sint |= val; // set software interrupt
    update();
}

void pl190vic::write_sicr(u32 val) {
    sint &= ~val; // clear software interrupt
    update();
}

void pl190vic::write_addr(u32 val) {
    // Writing VICVectAddr signals EOI and must not clear VICIntEnable (inte).
    update();
}

void pl190vic::write_vctrl(u32 val, size_t idx) {
    vctrl[idx] = val & VCTRL_M;
    update();
}

pl190vic::pl190vic(const sc_module_name& nm):
    peripheral(nm),
    m_ext_irq(0),
    irqs("irqs", 0x000),
    fiqs("fiqs", 0x004),
    risr("risr", 0x008),
    ints("ints", 0x00c),
    inte("inte", 0x010),
    iecr("iecr", 0x014),
    sint("sint", 0x018),
    sicr("sicr", 0x01c),
    prot("prot", 0x020),
    addr("addr", 0x030),
    defa("defa", 0x034),
    vaddr("vaddr", 0x100),
    vctrl("vctrl", 0x200),
    pid("pid", 0xfe0),
    cid("cid", 0xff0),
    in("in"),
    irq_in("irq_in"),
    irq_out("irq_out"),
    fiq_out("fiq_out") {
    irqs.allow_read_only();
    fiqs.allow_read_only();
    risr.allow_read_only();

    ints.allow_read_write();
    ints.on_write(&pl190vic::write_ints);

    inte.allow_read_write();
    inte.on_write(&pl190vic::write_inte);

    iecr.allow_read_write();
    iecr.on_write(&pl190vic::write_iecr);

    sint.allow_read_write();
    sint.on_write(&pl190vic::write_sint);

    sicr.allow_write_only();
    sicr.on_write(&pl190vic::write_sicr);

    prot.allow_read_write(); // not implemented

    addr.allow_read_write();
    addr.on_write(&pl190vic::write_addr);

    defa.allow_read_write();
    defa.on_write([&](u32 val) {
        defa = val;
        update();
    });

    vaddr.allow_read_write();
    vaddr.on_write([&](u32 val, size_t idx) {
        vaddr[idx] = val;
        update();
    });

    vctrl.allow_read_write();
    vctrl.on_write(&pl190vic::write_vctrl);

    pid.allow_read_only();
    cid.allow_read_only();
}

pl190vic::~pl190vic() {
    // nothing to do
}

void pl190vic::reset() {
    peripheral::reset();

    m_ext_irq = 0;
    for (auto& kv : irq_in) {
        if (kv.second->read())
            m_ext_irq |= 1u << kv.first;
    }

    for (unsigned int i = 0; i < pid.count(); i++)
        pid[i] = (AMBA_PID >> (i * 8)) & 0xff;

    for (unsigned int i = 0; i < cid.count(); i++)
        cid[i] = (AMBA_CID >> (i * 8)) & 0xff;

    update();
}

void pl190vic::gpio_notify(const gpio_target_socket& socket) {
    unsigned int nirq = irq_in.index_of(socket);
    const u32 mask = 1u << nirq;

    if (socket.read()) {
        m_ext_irq |= mask;
        log_debug("setting IRQ %u", nirq);
    } else {
        m_ext_irq &= ~mask;
        log_debug("cleared IRQ %u", nirq);
    }

    update();
}

VCML_EXPORT_MODEL(vcml::arm::pl190, name, args) {
    return new pl190vic(name);
}

} // namespace arm
} // namespace vcml
