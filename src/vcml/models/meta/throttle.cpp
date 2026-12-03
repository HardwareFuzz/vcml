/******************************************************************************
 *                                                                            *
 * Copyright (C) 2022 MachineWare GmbH                                        *
 * All Rights Reserved                                                        *
 *                                                                            *
 * This work is licensed under the terms described in the LICENSE file found  *
 * in the root directory of this source tree.                                 *
 *                                                                            *
 ******************************************************************************/

#include "vcml/models/meta/throttle.h"

namespace vcml {
namespace meta {

static u64 do_usleep(u64 delta) {
    u64 start = mwr::timestamp_us();
    mwr::usleep(delta);
    u64 end = mwr::timestamp_us();
    if (start >= end)
        return 0;
    u64 d = end - start;
    return d > delta ? d - delta : 0;
}

static u64 do_wait(u64 delta) {
    u64 start = mwr::timestamp_us();
    u64 end = mwr::timestamp_us() + delta;
    u64 t = start;
    while (t < end) {
        wait(SC_ZERO_TIME);
        t = mwr::timestamp_us();
    }

    u64 d = t - start;
    return d > delta ? d - delta : 0;
}

static u64 do_throttle(u64 delta, bool use_wait) {
    if (!delta)
        return 0;
#ifdef INSCIGHT_KTHREAD_THROTTLED
    INSCIGHT_KTHREAD_THROTTLED();
#endif
    u64 over = use_wait ? do_wait(delta) : do_usleep(delta);
#ifdef INSCIGHT_KTHREAD_UNTHROTTLED
    INSCIGHT_KTHREAD_UNTHROTTLED();
#endif
    return over;
}

static u64 throttle_time_us(const sc_time& t, double rtf) {
    if (rtf < 1e-6)
        return time_to_ps(t) / rtf / 1e6;
    if (rtf < 1e-3)
        return time_to_ns(t) / rtf / 1e3;
    return time_to_us(t) / rtf;
}

void throttle::update() {
    bool warned_zero_interval = false;
    while (true) {
        sc_time interval = update_interval.get();
        if (interval == SC_ZERO_TIME) {
            if (!warned_zero_interval) {
                log_warn("update_interval is zero; pausing throttling");
                warned_zero_interval = true;
            }
            if (m_throttling) {
                log_debug("throttling stopped");
                m_throttling = false;
            }
            m_extra = 0;
            wait(std::max(sc_time(10, SC_MS), sc_core::sc_get_time_resolution()));
            m_start = mwr::timestamp_us();
            continue;
        }

        warned_zero_interval = false;
        wait(interval);

        if (rtf > 0.0) {
            u64 now = mwr::timestamp_us();
            u64 real = (now >= m_start ? now - m_start : 0) + m_extra;
            u64 sysc = throttle_time_us(interval, rtf);

            if (sysc > real) {
                if (!m_throttling)
                    log_debug("throttling started");
                m_throttling = true;
                m_extra = do_throttle(sysc - real, m_use_wait);
            } else {
                m_extra = allow_overrun ? real - sysc : 0;
                if (m_throttling)
                    log_debug("throttling stopped");
                m_throttling = false;
            }

            m_start = mwr::timestamp_us();
        } else {
            if (m_throttling)
                log_debug("throttling stopped");
            m_throttling = false;
            m_extra = 0;
            m_start = mwr::timestamp_us();
        }
    }
}

throttle::throttle(const sc_module_name& nm):
    module(nm),
    m_throttling(false),
    m_use_wait(false),
    m_start(mwr::timestamp_us()),
    m_extra(0),
    rtf("rtf", 0.0),
    method("method", "sleep"),
    allow_overrun("allow_overrun", true),
    update_interval("update_interval", sc_time(rtf / 100.0, SC_SEC)) {
    if (rtf > 0.0) {
        SC_HAS_PROCESS(throttle);
        SC_THREAD(update);
    }

    if (method == "wait") {
        log_debug("using wait method");
        m_use_wait = true;
    } else if (method == "sleep") {
        log_debug("using sleep method");
        m_use_wait = false;
    } else {
        log_warn("unknown throttle method: \"%s\"", method.c_str());
        m_use_wait = false;
    }
}

void throttle::session_suspend() {
    m_start -= mwr::timestamp_us();
}

void throttle::session_resume() {
    m_start += mwr::timestamp_us();
    m_extra = 0;
}

VCML_EXPORT_MODEL(vcml::meta::throttle, name, args) {
    return new throttle(name);
}

} // namespace meta
} // namespace vcml
