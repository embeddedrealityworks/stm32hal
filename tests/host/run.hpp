#pragma once
// Starts a driver's sender and runs its interrupt until it completes.
#include <hal/error.hpp>

#include <async/connect.hpp>
#include <async/env.hpp>
#include <async/just_result_of.hpp>
#include <async/let_error.hpp>
#include <async/start_detached.hpp>
#include <async/start.hpp>
#include <async/stop_token.hpp>
#include <async/then.hpp>

#include <optional>
#include <utility>

struct outcome {
  bool                              done    = false;
  bool                              stopped = false;
  std::optional<erworks::hal::Error> error;

  auto ok() const -> bool { return done and not error; }
  auto pending() const -> bool { return not done and not error and not stopped; }
};

// Starts s; out must outlive it.
void start(auto s, outcome &out) {
  static_cast<void>(std::move(s) | async::then([&out] { out.done = true; }) |
         async::let_error([&out](erworks::hal::Error e) {
           return async::just_result_of([&out, e] { out.error = e; });
         }) |
         async::start_detached());
}

// Starts s, then calls isr() while raised() says its interrupt is pending.
auto run(auto s, auto raised, auto isr) -> outcome {
  outcome out;
  start(std::move(s), out);
  for (int n = 0; n < 1000 and out.pending() and raised(); ++n) {
    isr();
  }
  return out;
}

struct receiver {
  using is_receiver = void;
  outcome                    *out;
  async::inplace_stop_source *source;

  void set_value(auto &&...) const { out->done = true; }
  void set_error(erworks::hal::Error e) const { out->error = e; }
  void set_stopped() const { out->stopped = true; }
  [[nodiscard]] auto query(async::get_env_t) const {
    return async::prop{async::get_stop_token_t{}, source->get_token()};
  }
};

// Starts s, for stop(). Not start_detached: its stop handle holds a lock that
// an operation completing inside request_stop() takes again.
template <typename S>
struct stoppable {
  async::inplace_stop_source           source{};
  async::connect_result_t<S, receiver> op;

  stoppable(S s, outcome &out) : op{async::connect(std::move(s), receiver{&out, &source})} { async::start(op); }
  void stop() { source.request_stop(); }
};
