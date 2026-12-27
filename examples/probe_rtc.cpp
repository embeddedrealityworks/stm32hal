// Probe, the RTC with its alarm, wakeup timer and interrupt, and the supply
// voltage detector (built when PROBE_RTC is set).
#include "probe.hpp"

#include <hal/platform/power.hpp>
#include <hal/platform/rtc.hpp>

using namespace erworks::hal::units;

void probe_rtc() {
  using rtc = hal::rtc<mcu::rtc>;
  static_assert(hal::real_time_clock<rtc>);
  sink = rtc::init(2000 * ms).has_value();
  sink = rtc::alarm(rtc::now(), 10 * ms).has_value();
  sink = rtc::alarm_fired();
  rtc::backup(0, 1);
#ifndef PROBE_RTC_F1
  using tick = hal::rtc_wakeup_irq<rtc>;
  static_assert(hal::wakeup_timer<rtc> and sizeof(tick::irq) > 0);
  sink = rtc::wakeup(1000 * ms, 10 * ms).has_value();
  sink = tick::wait(0 * ms).has_value();
#endif
#ifdef PROBE_PVD
  using pvd = hal::pvd<mcu::pwr>;
  static_assert(sizeof(pvd::irq) > 0);
  pvd::enable();
  sink = pvd::low();
  sink = pvd::wait(0 * ms).has_value();
#endif
}
