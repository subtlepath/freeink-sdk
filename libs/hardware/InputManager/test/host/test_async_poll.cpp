// Async polling on the X4 against FreeRTOS on threads (async_stubs): the task still waits pollMs
// between passes, pollNow() runs a pass at once and returns only after a pass that began after the
// call, it gives up at its timeout and is a no-op without the task or on the task itself, and
// quiet() follows held keys, Power and the debounce window.
#include <InputManager.h>

#include <cassert>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <thread>

namespace {
using Clock = std::chrono::steady_clock;
constexpr int POWER_PIN = 3;     // X4 power key, active low
constexpr int CONFIRM_ADC = 2700;  // group 1 band for Confirm
constexpr int UP_ADC = 1500;       // group 2 band for Up
constexpr int IDLE_ADC = 4095;

long msSince(const Clock::time_point t0) {
  return static_cast<long>(std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - t0).count());
}

void sleepMs(const int ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

// Waits up to a second for `done`.
template <typename F>
bool within1s(F done) {
  const auto t0 = Clock::now();
  while (!done()) {
    if (msSince(t0) > 1000) return false;
    sleepMs(1);
  }
  return true;
}

void settle(InputManager& in) {
  fakeNow += 10;
  in.update();
}

void testQuiet() {
  InputManager in;
  in.begin();
  in.update();
  assert(in.quiet());

  // A key: unsettled, then held, then a release still settling, then quiet.
  adcValues[1] = CONFIRM_ADC;
  in.update();
  assert(in.isDebouncePending() && !in.quiet());
  settle(in);
  assert(in.isPressed(InputManager::BTN_CONFIRM) && !in.isDebouncePending() && !in.quiet());
  adcValues[1] = IDLE_ADC;
  in.update();
  assert(in.isPressed(InputManager::BTN_CONFIRM) && !in.quiet());
  settle(in);
  assert(!in.isPressed(InputManager::BTN_CONFIRM) && in.quiet());

  // Power, the same way.
  gpioLevels[POWER_PIN] = LOW;
  in.update();
  assert(!in.quiet());
  settle(in);
  assert(in.isPressed(InputManager::BTN_POWER) && !in.quiet());
  gpioLevels[POWER_PIN] = HIGH;
  in.update();
  assert(!in.quiet());
  settle(in);
  assert(in.quiet());

  // A bounce shorter than the window: not quiet while it is seen, quiet once the next sample
  // matches the committed state again.
  adcValues[2] = UP_ADC;
  in.update();
  assert(!in.quiet());
  adcValues[2] = IDLE_ADC;
  in.update();
  assert(in.quiet() && !in.isPressed(InputManager::BTN_UP));
}

void testPollNowWithoutTask() {
  InputManager in;
  in.begin();
  const unsigned before = passStarts;
  const auto t0 = Clock::now();
  in.pollNow(200);
  assert(msSince(t0) < 150);  // (bounds here only tell the two outcomes apart: a loaded machine stalls threads)
  assert(passStarts == before);
}

InputManager* asyncInput = nullptr;
std::atomic<bool> hookPollNow{false};
std::atomic<long> hookPollNowMs{-1};

uint8_t buttonHook() {
  if (hookPollNow.exchange(false)) {
    const auto t0 = Clock::now();
    asyncInput->pollNow(500);  // on the input task: must not wait for itself
    hookPollNowMs = msSince(t0);
  }
  return 0;
}

// One task with a long poll period, so a prompt pass can only come from pollNow().
constexpr uint32_t POLL_MS = 200;

void testCadence() {
  // First pass at start, then one every POLL_MS.
  assert(within1s([] { return passStarts > 0; }));
  const unsigned before = passStarts;
  sleepMs(1000);
  const unsigned passes = passStarts - before;
  assert(passes >= 2 && passes <= 8);
}

void testPollNowRunsAPassAtOnce() {
  for (int i = 0; i < 20; ++i) {
    ++callEpoch;
    const auto t0 = Clock::now();
    asyncInput->pollNow(100);
    const long took = msSince(t0);
    assert(epochPassEnds > 0);  // a pass that began after the call has read both groups
    assert(took < static_cast<long>(POLL_MS));  // before the next scheduled pass
    epochPassEnds = 0;
    sleepMs(i * 7 % 23);  // land at different points of the task's wait
  }
}

void testPollNowWaitsForAPassBegunAfterIt() {
  // Hold a pass inside its first ADC read, then ask: the pass in flight began before the call, so
  // pollNow() must also wait for the one after it. That one is held too, 50 ms longer, so an
  // answer from the pass in flight would come early and with no pass of this epoch finished.
  adcGateOpen = false;
  asyncInput->pollNow(0);
  assert(within1s([] { return adcHeld.load(); }));
  ++callEpoch;
  epochPassEnds = 0;
  std::thread opener([] {
    sleepMs(30);
    ++adcGateTokens;  // the pass in flight
    sleepMs(50);
    adcGateOpen = true;  // the pass after it
  });
  const auto t0 = Clock::now();
  asyncInput->pollNow(500);
  const long took = msSince(t0);
  const unsigned ended = epochPassEnds;
  opener.join();
  assert(ended > 0);
  assert(took >= 75 && took < 480);  // (the timeout is 500)
}

void testPollNowTimesOut() {
  adcGateOpen = false;
  asyncInput->pollNow(0);
  assert(within1s([] { return adcHeld.load(); }));
  const auto t0 = Clock::now();
  asyncInput->pollNow(30);
  const long took = msSince(t0);
  assert(took >= 25 && took < 400);
  adcGateOpen = true;
  // The late pass leaves a signal behind; the next request is not fooled by it.
  sleepMs(20);
  ++callEpoch;
  epochPassEnds = 0;
  asyncInput->pollNow(100);
  assert(epochPassEnds > 0);
}

void testPollNowOnTheInputTask() {
  hookPollNow = true;
  asyncInput->pollNow(100);
  assert(within1s([] { return hookPollNowMs.load() >= 0; }));
  assert(hookPollNowMs < 100);  // (waiting on itself would take 500)
}

void testQuietUnderTheTask() {
  // The task's own reads: a held key is seen by quiet() from the app's thread.
  adcValues[1] = CONFIRM_ADC;
  asyncInput->pollNow(50);
  assert(!asyncInput->quiet());
  fakeNow += 10;
  asyncInput->pollNow(50);
  assert(asyncInput->isPressed(InputManager::BTN_CONFIRM) && !asyncInput->quiet());
  adcValues[1] = IDLE_ADC;
  asyncInput->pollNow(50);
  fakeNow += 10;
  asyncInput->pollNow(50);
  assert(asyncInput->quiet());
  uint8_t b = 0xFF;
  assert(asyncInput->popPress(b) && b == InputManager::BTN_CONFIRM);
}
}  // namespace

int main() {
  for (auto& level : gpioLevels) level = HIGH;
  for (auto& adc : adcValues) adc = IDLE_ADC;

  testQuiet();
  testPollNowWithoutTask();

  asyncInput = new InputManager;  // never freed: its task runs until exit
  asyncInput->begin();
  InputManager::setButtonHook(buttonHook);
  asyncInput->beginAsync(2, POLL_MS);
  testCadence();
  testPollNowRunsAPassAtOnce();
  testPollNowWaitsForAPassBegunAfterIt();
  testPollNowTimesOut();
  testPollNowOnTheInputTask();
  testQuietUnderTheTask();

  std::puts("Async polling: cadence, pollNow (prompt pass, pass begun after the call, timeout, no task, on the task) and quiet passed");
  std::fflush(stdout);
  std::_Exit(0);  // the input task never returns
}
