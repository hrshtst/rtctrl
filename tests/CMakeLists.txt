include(Catch)

add_executable(unit_tests
  unit/smoke_test.cpp
  unit/ptp_bundle_test.cpp
  ${CMAKE_SOURCE_DIR}/apps/plan/ptp_bundle.cpp
  unit/attitude_test.cpp
  unit/command_offset_test.cpp
  unit/model_test.cpp
  unit/link_force_test.cpp
  unit/force_budget_test.cpp
  unit/force_budget_config_test.cpp
  unit/model_torque_test.cpp
  unit/ilc_update_test.cpp
  unit/follow_learn_test.cpp
  unit/link_force_substep_test.cpp
  unit/link_force_log_test.cpp
  unit/async_writer_test.cpp
  unit/async_zvs_writer_test.cpp
  unit/realtime_test.cpp
  unit/link_force_bundle_test.cpp
  unit/posture_test.cpp
  unit/trajectory_test.cpp
  unit/spline_trajectory_test.cpp
  unit/zvs_trajectory_test.cpp
  unit/ptp_planner_test.cpp
  unit/ptp_config_test.cpp
  unit/follow_config_test.cpp
  unit/follow_run_test.cpp
  unit/follow_offset_test.cpp
  unit/posture_reference_test.cpp
  unit/track_run_test.cpp
  unit/track_config_test.cpp
  unit/ik_test.cpp
  unit/dxl_test.cpp
  unit/wire_budget_test.cpp
  unit/status_parser_test.cpp
  unit/cycle_timing_test.cpp
  unit/reply_pacing_test.cpp
  unit/cycle_record_test.cpp
  unit/timing_log_test.cpp
  unit/hw_test.cpp
  unit/hw_bounded_read_test.cpp
  unit/hw_modes_test.cpp
  unit/reply_paced_arm_test.cpp
  unit/gravity_test.cpp
  unit/joint_pd_test.cpp
  unit/runner_test.cpp
  unit/computed_torque_test.cpp
  unit/track_common_test.cpp
  unit/two_mass_arm_test.cpp
  unit/lagged_arm_test.cpp
  unit/gap_arm_test.cpp
  unit/command_current_test.cpp
  unit/vendor_gravity_test.cpp
  unit/efl_test.cpp
  unit/adaptive_position_test.cpp
  unit/study_metrics_test.cpp
  unit/ident_common_test.cpp
  unit/gravity_demo_test.cpp
  unit/gravity_support_test.cpp
  unit/wrist_pd_support_test.cpp
  unit/pd_gains_option_test.cpp
  unit/track_support_test.cpp
  unit/motion_envelope_test.cpp
  unit/breakaway_probe_test.cpp
  unit/breakaway_sequence_test.cpp
  unit/teach_config_test.cpp
  unit/teach_recording_test.cpp
  unit/bringup_test.cpp
  unit/dxl_parameters_test.cpp
  unit/baud_switch_test.cpp
  unit/x7_common_test.cpp
  unit/key_reader_test.cpp
  unit/operator_console_test.cpp
  unit/current_start_test.cpp
  unit/reply_paced_1khz_test.cpp
  unit/motion_envelope_config_test.cpp
  unit/joint_pd_setup_test.cpp
  unit/stop_signal_test.cpp
  unit/cycle_log_test.cpp
  unit/regressor_feedforward_test.cpp)
target_link_libraries(unit_tests PRIVATE rtctrl::rtctrl Catch2::Catch2WithMain)
# track_common_test preserves the backed-up practical app orchestration
# (settle gate and latency verification) directly from apps.
target_include_directories(unit_tests PRIVATE ${CMAKE_SOURCE_DIR}/apps)
# Test code refers to models/ and config/ by repo-root-relative paths.
catch_discover_tests(unit_tests
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PROPERTIES LABELS unit)

# Replaces the global operator new to count allocations, so it cannot
# share an executable with the other unit tests.
add_executable(alloc_free_tests unit/alloc_free_test.cpp)
target_link_libraries(alloc_free_tests PRIVATE rtctrl::rtctrl
                      Catch2::Catch2WithMain)
catch_discover_tests(alloc_free_tests
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PROPERTIES LABELS unit)

add_test(NAME x7_plan_ptp_generates_example
  COMMAND x7_plan_ptp --config config/ptp_example.toml
          --output build/test_ptp_example.zvs
          --diagnostics build/test_ptp_example.csv --motion-time 0.2)
set_tests_properties(x7_plan_ptp_generates_example PROPERTIES
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PASS_REGULAR_EXPRESSION "wrote .* frames"
  LABELS unit)

add_test(NAME x7_plan_ptp_generates_pick_example
  COMMAND x7_plan_ptp --config config/ptp_pick_example.toml
          --output build/test_ptp_pick_example.zvs
          --diagnostics build/test_ptp_pick_example.csv)
set_tests_properties(x7_plan_ptp_generates_pick_example PROPERTIES
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PASS_REGULAR_EXPRESSION "IK warnings: 0"
  LABELS unit)

add_test(NAME x7_plan_ptp_bundle_smoke
  COMMAND bash ${CMAKE_SOURCE_DIR}/tests/integration/ptp_bundle_smoke.sh
          $<TARGET_FILE:x7_plan_ptp>
          ${CMAKE_SOURCE_DIR}/config/ptp_example.toml
          ${CMAKE_BINARY_DIR}/ptp_bundle_smoke)
set_tests_properties(x7_plan_ptp_bundle_smoke PROPERTIES
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PASS_REGULAR_EXPRESSION "PTP bundle creation and replay OK"
  LABELS integration)

add_test(NAME x7_force_budget_smoke
  COMMAND bash ${CMAKE_SOURCE_DIR}/tests/integration/force_budget_smoke.sh
          $<TARGET_FILE:x7_plan_ptp>
          $<TARGET_FILE:x7_force_budget>
          ${CMAKE_SOURCE_DIR}/config/ptp_example.toml
          ${CMAKE_SOURCE_DIR}/models/crane_x7/crane_x7.ztk
          ${CMAKE_BINARY_DIR}/force_budget_smoke)
set_tests_properties(x7_force_budget_smoke PROPERTIES
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PASS_REGULAR_EXPRESSION "force budget smoke OK"
  LABELS integration)

add_test(NAME x7_model_torque_smoke
  COMMAND bash ${CMAKE_SOURCE_DIR}/tests/integration/model_torque_smoke.sh
          $<TARGET_FILE:x7_model_torque>
          ${CMAKE_SOURCE_DIR}/models/crane_x7/crane_x7.ztk
          ${CMAKE_BINARY_DIR}/model_torque_smoke)
set_tests_properties(x7_model_torque_smoke PROPERTIES
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PASS_REGULAR_EXPRESSION "model torque smoke OK"
  LABELS integration)

add_test(NAME x7_follow_learn_smoke
  COMMAND bash ${CMAKE_SOURCE_DIR}/tests/integration/follow_learn_smoke.sh
          $<TARGET_FILE:x7_follow_learn>
          $<TARGET_FILE:x7_plan_ptp>
          $<TARGET_FILE:x7_follow_sim>
          ${CMAKE_SOURCE_DIR}/config/ptp_example.toml
          ${CMAKE_SOURCE_DIR}/config/follow_example.toml
          ${CMAKE_SOURCE_DIR}/config/follow_learn_example.toml
          ${CMAKE_SOURCE_DIR}/models/crane_x7/crane_x7.ztk
          ${CMAKE_SOURCE_DIR}/config/crane_x7.toml
          ${CMAKE_BINARY_DIR}/follow_learn_smoke)
set_tests_properties(x7_follow_learn_smoke PROPERTIES
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PASS_REGULAR_EXPRESSION "follow learn smoke OK"
  LABELS integration)

# The learning loop in simulation: four ILC trials on the pick example
# with the servo-like follower.
add_test(NAME x7_follow_learn_loop_smoke
  COMMAND bash ${CMAKE_SOURCE_DIR}/tests/integration/follow_learn_loop_smoke.sh
          $<TARGET_FILE:x7_follow_learn>
          $<TARGET_FILE:x7_plan_ptp>
          $<TARGET_FILE:x7_follow_sim>
          ${CMAKE_SOURCE_DIR}/config/ptp_pick_example.toml
          ${CMAKE_SOURCE_DIR}/config/follow_sim_servo_like.toml
          ${CMAKE_SOURCE_DIR}/models/crane_x7/crane_x7.ztk
          ${CMAKE_SOURCE_DIR}/config/crane_x7.toml
          ${CMAKE_BINARY_DIR}/follow_learn_loop_smoke)
set_tests_properties(x7_follow_learn_loop_smoke PROPERTIES
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PASS_REGULAR_EXPRESSION "follow learn loop smoke OK"
  LABELS integration)

# The force-budget screen is offline: CLI errors reject before any model,
# reference, or bus work (no "bus:" line ever).
add_test(NAME x7_force_budget_requires_config COMMAND x7_force_budget)
set_tests_properties(x7_force_budget_requires_config PROPERTIES
  PASS_REGULAR_EXPRESSION "--config is required"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME x7_force_budget_rejects_unknown_option
  COMMAND x7_force_budget --config config/force_budget_example.toml --port x)
set_tests_properties(x7_force_budget_rejects_unknown_option PROPERTIES
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PASS_REGULAR_EXPRESSION "unknown option: --port"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME x7_force_budget_help COMMAND x7_force_budget --help)
set_tests_properties(x7_force_budget_help PROPERTIES
  PASS_REGULAR_EXPRESSION "usage: x7_force_budget --config FILE"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)

add_test(NAME x7_follow_bundle_smoke
  COMMAND bash ${CMAKE_SOURCE_DIR}/tests/integration/follow_bundle_smoke.sh
          $<TARGET_FILE:x7_follow_sim>
          $<TARGET_FILE:x7_plan_ptp>
          ${CMAKE_SOURCE_DIR}/config/ptp_example.toml
          ${CMAKE_SOURCE_DIR}/models/crane_x7/crane_x7.ztk
          ${CMAKE_SOURCE_DIR}/config/crane_x7.toml
          ${CMAKE_BINARY_DIR}/follow_bundle_smoke)
set_tests_properties(x7_follow_bundle_smoke PROPERTIES
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PASS_REGULAR_EXPRESSION "follow bundle creation and replay OK"
  LABELS integration)

# x7_follow only gets --check or a refusal, with a --port that does not
# exist: it never opens a bus.
add_test(NAME x7_follow_offset_smoke
  COMMAND bash ${CMAKE_SOURCE_DIR}/tests/integration/follow_offset_smoke.sh
          $<TARGET_FILE:x7_follow_sim>
          $<TARGET_FILE:x7_follow>
          $<TARGET_FILE:x7_plan_ptp>
          $<TARGET_FILE:x7_follow_learn>
          ${CMAKE_SOURCE_DIR}/config/ptp_example.toml
          ${CMAKE_SOURCE_DIR}/models/crane_x7/crane_x7.ztk
          ${CMAKE_SOURCE_DIR}/config/crane_x7.toml
          ${CMAKE_BINARY_DIR}/follow_offset_smoke)
set_tests_properties(x7_follow_offset_smoke PROPERTIES
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PASS_REGULAR_EXPRESSION "follow offset smoke OK"
  FAIL_REGULAR_EXPRESSION "bus:"
  LABELS integration)

add_test(NAME x7_follow_sim_servo_like_smoke
  COMMAND bash ${CMAKE_SOURCE_DIR}/tests/integration/follow_servo_like_smoke.sh
          $<TARGET_FILE:x7_follow_sim>
          $<TARGET_FILE:x7_plan_ptp>
          ${CMAKE_SOURCE_DIR}/config/ptp_example.toml
          ${CMAKE_SOURCE_DIR}/config/follow_sim_servo_like.toml
          ${CMAKE_SOURCE_DIR}/config/follow_example.toml
          ${CMAKE_BINARY_DIR}/follow_servo_like_smoke)
set_tests_properties(x7_follow_sim_servo_like_smoke PROPERTIES
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PASS_REGULAR_EXPRESSION "follow servo-like simulation smoke OK"
  LABELS integration)

add_test(NAME x7_follow_link_force_smoke
  COMMAND bash ${CMAKE_SOURCE_DIR}/tests/integration/link_force_smoke.sh
          follow
          $<TARGET_FILE:x7_follow_sim>
          $<TARGET_FILE:x7_plan_ptp>
          ${CMAKE_SOURCE_DIR}/config/ptp_example.toml
          ${CMAKE_SOURCE_DIR}/models/crane_x7/crane_x7.ztk
          ${CMAKE_SOURCE_DIR}/config/crane_x7.toml
          ${CMAKE_SOURCE_DIR}/config/link_force_example.toml
          ${CMAKE_BINARY_DIR}/follow_link_force_smoke)
set_tests_properties(x7_follow_link_force_smoke PROPERTIES
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PASS_REGULAR_EXPRESSION "link force smoke OK \\(follow\\)"
  LABELS integration)

add_test(NAME x7_track_link_force_smoke
  COMMAND bash ${CMAKE_SOURCE_DIR}/tests/integration/link_force_smoke.sh
          track
          $<TARGET_FILE:x7_track_sim>
          $<TARGET_FILE:x7_plan_ptp>
          ${CMAKE_SOURCE_DIR}/config/ptp_example.toml
          ${CMAKE_SOURCE_DIR}/models/crane_x7/crane_x7.ztk
          ${CMAKE_SOURCE_DIR}/config/crane_x7.toml
          ${CMAKE_SOURCE_DIR}/config/link_force_example.toml
          ${CMAKE_BINARY_DIR}/track_link_force_smoke)
set_tests_properties(x7_track_link_force_smoke PROPERTIES
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PASS_REGULAR_EXPRESSION "link force smoke OK \\(track\\)"
  LABELS integration)

add_test(NAME x7_track_bundle_smoke
  COMMAND bash ${CMAKE_SOURCE_DIR}/tests/integration/track_bundle_smoke.sh
          $<TARGET_FILE:x7_track_sim>
          $<TARGET_FILE:x7_plan_ptp>
          ${CMAKE_SOURCE_DIR}/config/ptp_example.toml
          ${CMAKE_SOURCE_DIR}/models/crane_x7/crane_x7.ztk
          ${CMAKE_SOURCE_DIR}/config/crane_x7.toml
          ${CMAKE_BINARY_DIR}/track_bundle_smoke)
set_tests_properties(x7_track_bundle_smoke PROPERTIES
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PASS_REGULAR_EXPRESSION "track bundle creation and replay OK"
  LABELS integration)

add_test(NAME x7_track_plot_smoke
  COMMAND ${CMAKE_COMMAND} -E env
    UV_CACHE_DIR=${CMAKE_BINARY_DIR}/uv-cache
    MPLCONFIGDIR=${CMAKE_BINARY_DIR}/mpl-cache
    uv run --project tools
    bash ${CMAKE_SOURCE_DIR}/tests/integration/track_plot_smoke.sh
      ${CMAKE_SOURCE_DIR}/tests/integration/track_bundle_smoke.sh
      $<TARGET_FILE:x7_track_sim>
      $<TARGET_FILE:x7_plan_ptp>
      ${CMAKE_SOURCE_DIR}/config/ptp_example.toml
      ${CMAKE_SOURCE_DIR}/models/crane_x7/crane_x7.ztk
      ${CMAKE_SOURCE_DIR}/config/crane_x7.toml
      ${CMAKE_SOURCE_DIR}/tools/plot/track_comparison.py
      ${CMAKE_BINARY_DIR}/track_plot_smoke)
set_tests_properties(x7_track_plot_smoke PROPERTIES
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PASS_REGULAR_EXPRESSION "track telemetry plotting OK"
  LABELS integration)

add_test(NAME x7_follow_plot_smoke
  COMMAND ${CMAKE_COMMAND} -E env
    UV_CACHE_DIR=${CMAKE_BINARY_DIR}/uv-cache
    MPLCONFIGDIR=${CMAKE_BINARY_DIR}/mpl-cache
    uv run --project tools
    bash ${CMAKE_SOURCE_DIR}/tests/integration/follow_plot_smoke.sh
      ${CMAKE_SOURCE_DIR}/tests/integration/follow_bundle_smoke.sh
      $<TARGET_FILE:x7_follow_sim>
      $<TARGET_FILE:x7_plan_ptp>
      ${CMAKE_SOURCE_DIR}/config/ptp_example.toml
      ${CMAKE_SOURCE_DIR}/models/crane_x7/crane_x7.ztk
      ${CMAKE_SOURCE_DIR}/config/crane_x7.toml
      ${CMAKE_SOURCE_DIR}/tools/plot/follow_tracking.py
      ${CMAKE_SOURCE_DIR}/tools/plot/follow_mode_comparison.py
      ${CMAKE_BINARY_DIR}/follow_plot_smoke)
set_tests_properties(x7_follow_plot_smoke PROPERTIES
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PASS_REGULAR_EXPRESSION "follow telemetry plotting OK"
  LABELS integration)

add_test(NAME x7_plan_ptp_plot_smoke
  COMMAND ${CMAKE_COMMAND} -E env
    UV_CACHE_DIR=${CMAKE_BINARY_DIR}/uv-cache
    MPLCONFIGDIR=${CMAKE_BINARY_DIR}/mpl-cache
    uv run --project tools
    bash ${CMAKE_SOURCE_DIR}/tests/integration/ptp_plot_smoke.sh
      $<TARGET_FILE:x7_plan_ptp>
      ${CMAKE_SOURCE_DIR}/tools/plot/ptp_trajectory.py
      ${CMAKE_SOURCE_DIR}/config/ptp_example.toml
      ${CMAKE_BINARY_DIR}/ptp_plot_smoke)
set_tests_properties(x7_plan_ptp_plot_smoke PROPERTIES
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PASS_REGULAR_EXPRESSION "PTP diagnostics plotting OK"
  LABELS integration)

add_executable(integration_tests
  integration/sim_arm_test.cpp
  integration/sim_friction_test.cpp
  integration/link_force_sim_test.cpp
  integration/link_force_run_test.cpp
  integration/pty_test.cpp
  integration/thread_test.cpp
  integration/gravity_sim_test.cpp
  integration/gravity_1khz_sim_test.cpp
  integration/joint_pd_1khz_sim_test.cpp
  integration/skipped_code_sim_test.cpp
  integration/joint_pd_elbow_sim_test.cpp
  integration/elbow_track_explore_sim_test.cpp
  integration/elbow_track_sim_test.cpp
  integration/joint_track_sim_test.cpp
  integration/arm_track_sim_test.cpp
  integration/arm_track_explore_sim_test.cpp
  integration/breakaway_probe_sim_test.cpp
  integration/breakaway_sequence_sim_test.cpp
  integration/tracking_sim_test.cpp
  integration/ident_sim_test.cpp
  integration/quiesce_pty_test.cpp
  integration/bounded_read_pty_test.cpp)
target_link_libraries(integration_tests PRIVATE rtctrl::rtctrl
  Catch2::Catch2WithMain)
# ident_sim_test drives the app-layer IdentRun and TwoMassArm fixture.
target_include_directories(integration_tests PRIVATE
  ${CMAKE_SOURCE_DIR}/apps)
catch_discover_tests(integration_tests
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PROPERTIES LABELS integration)

# The reply-paced arm over the pty emulator. Its own executable so that it
# can run alone (RUN_SERIAL): the lost-reply case uses a 4 ms read budget
# and the loop's 10 ms stop rule, which a normally scheduled emulator meets
# only without the parallel suite's load (observed 2026-11-28 under
# ctest -j 8: a read failed before the scripted fault).
# arm::CurrentSession's tests (current_session_pty_test.cpp) run a session
# on the same loop and share the executable.
add_executable(reply_paced_pty_tests integration/reply_paced_pty_test.cpp
  integration/current_session_pty_test.cpp)
target_link_libraries(reply_paced_pty_tests PRIVATE rtctrl::rtctrl
  Catch2::Catch2WithMain)
catch_discover_tests(reply_paced_pty_tests
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PROPERTIES LABELS integration RUN_SERIAL TRUE)

# The bounded read's deadline with a receiver paused across it. This
# executable defines read() (one armed call pauses), so it stays apart from
# the other integration tests.
add_executable(bounded_read_deadline_test
  integration/bounded_read_deadline_test.cpp)
target_link_libraries(bounded_read_deadline_test PRIVATE rtctrl::rtctrl
  Catch2::Catch2WithMain ${CMAKE_DL_LIBS})
catch_discover_tests(bounded_read_deadline_test
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PROPERTIES LABELS integration)

# The recorded motion as check_float_log.py's arm-pd replay rebuilds it
# (tests/integration/track_motion.py) against the C++ it ports
# (track_motion_dump: model::ZvsTrajectory, SplineTrajectory::fromZvs and
# gravity/track_support.hpp's trackColumn; no bus contact), double for
# double on generated motions, and the files both refuse.
add_executable(track_motion_dump integration/track_motion_dump.cpp)
target_link_libraries(track_motion_dump PRIVATE rtctrl::rtctrl)
target_include_directories(track_motion_dump PRIVATE ${CMAKE_SOURCE_DIR}/apps)
add_test(NAME track_motion_port
  COMMAND python3 ${CMAKE_SOURCE_DIR}/tests/integration/track_motion_port_test.py
    $<TARGET_FILE:track_motion_dump> ${CMAKE_BINARY_DIR}/track_motion_port
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(track_motion_port PROPERTIES
  PASS_REGULAR_EXPRESSION "track motion port OK"
  LABELS unit)

# Dataset-integrity regressions for the offline analysis (frozen vs
# live-integrator merge refusal, frozen-bias record validity). The
# build-local uv cache keeps the test hermetic — restricted
# environments cannot write ~/.cache/uv (review finding).
add_test(NAME ident_analysis_merge_guards
  COMMAND ${CMAKE_COMMAND} -E env
    UV_CACHE_DIR=${CMAKE_BINARY_DIR}/uv-cache
    uv run --project tools python tools/test_ident_analysis.py
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(ident_analysis_merge_guards PROPERTIES LABELS unit)

# Timing-summary reductions and criteria on synthetic probe and app logs.
add_test(NAME timing_summary_regressions
  COMMAND ${CMAKE_COMMAND} -E env
    UV_CACHE_DIR=${CMAKE_BINARY_DIR}/uv-cache
    uv run --project tools python tools/test_timing_summary.py
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(timing_summary_regressions PROPERTIES
  PASS_REGULAR_EXPRESSION "timing summary regressions OK"
  LABELS unit)

# Follow-log learnability evidence (anatomy, repeatability, feedforward
# prediction) on synthetic logs with planted parameters.
add_test(NAME follow_learnability_regressions
  COMMAND ${CMAKE_COMMAND} -E env
    UV_CACHE_DIR=${CMAKE_BINARY_DIR}/uv-cache
    uv run --project tools python tools/test_follow_learnability.py
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(follow_learnability_regressions PROPERTIES
  PASS_REGULAR_EXPRESSION "follow learnability regressions OK"
  LABELS unit)

# The learning study harness: plan parsing, configuration derivation, the
# acceptance checks on synthetic curves, the summary, and plans end to end
# through stand-ins for x7_plan_ptp, x7_follow_sim and x7_follow_learn.
add_test(NAME follow_learn_study_regressions
  COMMAND ${CMAKE_COMMAND} -E env
    UV_CACHE_DIR=${CMAKE_BINARY_DIR}/uv-cache
    uv run --project tools python tools/test_follow_learn_study.py
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(follow_learn_study_regressions PROPERTIES
  PASS_REGULAR_EXPRESSION "follow learn study regressions OK"
  LABELS unit)

# Near-1 kHz feedback limits (rate windows, gap percentiles, failures)
# on synthetic x7_bus_timing logs.
add_test(NAME rate_limits_regressions
  COMMAND ${CMAKE_COMMAND} -E env
    UV_CACHE_DIR=${CMAKE_BINARY_DIR}/uv-cache
    uv run --project tools python tools/test_rate_limits.py
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(rate_limits_regressions PROPERTIES
  PASS_REGULAR_EXPRESSION "rate limits regressions OK"
  LABELS unit)

# Per-phase joint excursions of an x7_pd log (peak against final
# displacement, the three limiter counts) on a synthetic log.
add_test(NAME pd_phases_regressions
  COMMAND ${CMAKE_COMMAND} -E env
    UV_CACHE_DIR=${CMAKE_BINARY_DIR}/uv-cache
    uv run --project tools python tools/test_pd_phases.py
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(pd_phases_regressions PROPERTIES
  PASS_REGULAR_EXPRESSION "pd phases regressions OK"
  LABELS unit)

# The hands-off hold of an x7_pd log scored against the owner's criteria
# (H1 to H3 over the 6 s window; PASS, MISS or INDETERMINATE) on synthetic
# logs.
add_test(NAME pd_hold_regressions
  COMMAND ${CMAKE_COMMAND} -E env
    UV_CACHE_DIR=${CMAKE_BINARY_DIR}/uv-cache
    uv run --project tools python tools/test_pd_hold.py
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(pd_hold_regressions PROPERTIES
  PASS_REGULAR_EXPRESSION "pd hold regressions OK"
  LABELS unit)

# The return of an x7_pd step run scored against the owner's criteria (C1
# to C4 over the 4 s after the reference step, C5 recorded; PASS, MISS or
# INDETERMINATE) on synthetic logs.
add_test(NAME pd_step_regressions
  COMMAND ${CMAKE_COMMAND} -E env
    UV_CACHE_DIR=${CMAKE_BINARY_DIR}/uv-cache
    uv run --project tools python tools/test_pd_step.py
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(pd_step_regressions PROPERTIES
  PASS_REGULAR_EXPRESSION "pd step regressions OK"
  LABELS unit)

# The plain report of an x7_pd --track log (its outcome, the home move, the
# arrival, the motion, the speeds, torques, bounds and steps; no verdict) on
# synthetic logs.
add_test(NAME pd_track_regressions
  COMMAND ${CMAKE_COMMAND} -E env
    UV_CACHE_DIR=${CMAKE_BINARY_DIR}/uv-cache
    uv run --project tools python tools/test_pd_track.py
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(pd_track_regressions PROPERTIES
  PASS_REGULAR_EXPRESSION "pd track regressions OK"
  LABELS unit)

# The second by second trace of the PD joint in an x7_pd log (the error's
# swing, its reversals, the capped rows; the flags that stop a sitting
# between two powered runs) on synthetic logs.
add_test(NAME pd_osc_regressions
  COMMAND ${CMAKE_COMMAND} -E env
    UV_CACHE_DIR=${CMAKE_BINARY_DIR}/uv-cache
    uv run --project tools python tools/test_pd_osc.py
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(pd_osc_regressions PROPERTIES
  PASS_REGULAR_EXPRESSION "pd osc regressions OK"
  LABELS unit)

# The one decision between two powered runs of x7_pd --joint all (next run
# allowed or pause for review), its rule case by case; no log is read.
add_test(NAME pd_between_regressions
  COMMAND ${CMAKE_COMMAND} -E env
    UV_CACHE_DIR=${CMAKE_BINARY_DIR}/uv-cache
    uv run --project tools python tools/test_pd_between.py
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(pd_between_regressions PROPERTIES
  PASS_REGULAR_EXPRESSION "pd between regressions OK"
  LABELS unit)

# x7_pd --breakaway logs read back (interval, still position, approach,
# current medians, repeatability) on synthetic logs.
add_test(NAME breakaway_regressions
  COMMAND ${CMAKE_COMMAND} -E env
    UV_CACHE_DIR=${CMAKE_BINARY_DIR}/uv-cache
    uv run --project tools python tools/test_breakaway.py
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(breakaway_regressions PROPERTIES
  PASS_REGULAR_EXPRESSION "breakaway regressions OK"
  LABELS unit)

# SI profile flags: strict nonnegative doubles; raw and SI forms of
# one register are mutually exclusive. Both reject before any bus
# contact.
add_test(NAME x7_set_param_rejects_negative_si
  COMMAND x7_set_param --profile-vel-si -1.0)
set_tests_properties(x7_set_param_rejects_negative_si PROPERTIES
  PASS_REGULAR_EXPRESSION "invalid value"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME x7_set_param_rejects_raw_and_si
  COMMAND x7_set_param --profile-vel 100 --profile-vel-si 1.0)
set_tests_properties(x7_set_param_rejects_raw_and_si PROPERTIES
  PASS_REGULAR_EXPRESSION "not both"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)

# x7_float --log must fail fast, BEFORE any bus contact: a missing
# value, a flag-looking value ("--log --bogus" must not create
# ./--bogus and proceed — review finding), and an unopenable path all
# reject without a session (no "bus:" line).
add_test(NAME x7_float_rejects_valueless_log COMMAND x7_float --log)
set_tests_properties(x7_float_rejects_valueless_log PROPERTIES
  PASS_REGULAR_EXPRESSION "--log requires a value" LABELS unit)
add_test(NAME x7_float_rejects_flag_as_log_value
  COMMAND x7_float --log --bogus)
set_tests_properties(x7_float_rejects_flag_as_log_value PROPERTIES
  PASS_REGULAR_EXPRESSION "--log requires a value" LABELS unit)
add_test(NAME x7_track_rejects_flag_as_log_value
  COMMAND x7_track --log --bogus)
set_tests_properties(x7_track_rejects_flag_as_log_value PROPERTIES
  PASS_REGULAR_EXPRESSION "--log requires a value" LABELS unit)
# The log open now happens after the vendor-calibration gate, so
# these three run the vendor config from the repo root to reach it.
# All still fail BEFORE any bus contact.
add_test(NAME x7_float_rejects_unopenable_log
  COMMAND x7_float --config config/crane_x7_vendor_scale.toml
          --log /nonexistent-rtctrl-dir/f.csv 20
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(x7_float_rejects_unopenable_log PROPERTIES
  PASS_REGULAR_EXPRESSION "cannot open log file"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
# --log is REQUIRED (un-parking condition, review finding: the
# stated unique-filename rule was advisory) ...
add_test(NAME x7_float_requires_log
  COMMAND x7_float --config config/crane_x7_vendor_scale.toml 20
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(x7_float_requires_log PROPERTIES
  PASS_REGULAR_EXPRESSION "--log is REQUIRED"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
# ...and created EXCLUSIVELY: an existing file (here a stable repo
# file, which "wx" can never truncate) is refused, not overwritten.
add_test(NAME x7_float_rejects_existing_log
  COMMAND x7_float --config config/crane_x7_vendor_scale.toml
          --log README.md 20
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(x7_float_rejects_existing_log PROPERTIES
  PASS_REGULAR_EXPRESSION "already exists"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
# The marker-anchored protocol needs deadline + window; a shorter run
# would bypass the marker guarantee (review finding).
add_test(NAME x7_float_rejects_short_duration COMMAND x7_float 2)
set_tests_properties(x7_float_rejects_short_duration PROPERTIES
  PASS_REGULAR_EXPRESSION "shorter than the marker deadline"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
# 18-19 s would fit deadline+window with at most one second of margin —
# the outer deadline could truncate an edge-started window (review
# finding); the enforced minimum is 20 s.
add_test(NAME x7_float_rejects_marginless_duration COMMAND x7_float 19)
set_tests_properties(x7_float_rejects_marginless_duration PROPERTIES
  PASS_REGULAR_EXPRESSION "shorter than the marker deadline"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
# Demonstration evaluation timing is strict, bounded, and normal-mode
# only. Every rejection happens before config loading or bus contact.
add_test(NAME x7_float_rejects_valueless_evaluation_time
  COMMAND x7_float --evaluation-time)
set_tests_properties(x7_float_rejects_valueless_evaluation_time PROPERTIES
  PASS_REGULAR_EXPRESSION "--evaluation-time requires a value"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME x7_float_rejects_malformed_evaluation_time
  COMMAND x7_float --evaluation-time nan)
set_tests_properties(x7_float_rejects_malformed_evaluation_time PROPERTIES
  PASS_REGULAR_EXPRESSION "invalid evaluation time"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME x7_float_rejects_out_of_range_evaluation_time
  COMMAND x7_float --evaluation-time 51 60)
set_tests_properties(x7_float_rejects_out_of_range_evaluation_time PROPERTIES
  PASS_REGULAR_EXPRESSION "outside the reviewed"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME x7_float_reports_exact_low_evaluation_time
  COMMAND x7_float --evaluation-time 4.99 20)
set_tests_properties(x7_float_reports_exact_low_evaluation_time PROPERTIES
  PASS_REGULAR_EXPRESSION "evaluation time 4.99 s is outside"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME x7_float_reports_exact_high_evaluation_time
  COMMAND x7_float --evaluation-time 50.01 60)
set_tests_properties(x7_float_reports_exact_high_evaluation_time PROPERTIES
  PASS_REGULAR_EXPRESSION "evaluation time 50.01 s is outside"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME x7_float_rejects_evaluation_time_with_feel
  COMMAND x7_float --feel --evaluation-time 10 20)
set_tests_properties(x7_float_rejects_evaluation_time_with_feel PROPERTIES
  PASS_REGULAR_EXPRESSION "not used with --feel"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME x7_float_rejects_short_custom_evaluation_deadline
  COMMAND x7_float --evaluation-time 20 29)
set_tests_properties(x7_float_rejects_short_custom_evaluation_deadline PROPERTIES
  PASS_REGULAR_EXPRESSION "30.0 s minimum"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
# A valid longer demonstration window clears timing validation and
# reaches the next pre-bus gate (the required log), without hardware.
add_test(NAME x7_float_accepts_longer_evaluation_time_contract
  COMMAND x7_float --config config/crane_x7_vendor_scale.toml
          --evaluation-time 20 30)
set_tests_properties(x7_float_accepts_longer_evaluation_time_contract PROPERTIES
  PASS_REGULAR_EXPRESSION "--log is REQUIRED"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
# A malformed command_torque_scale must reject before any bus contact
# at the APPLICATION level too (review finding).
add_test(NAME x7_float_rejects_malformed_scale
  COMMAND x7_float --config tests/data/crane_x7_bad_scale.toml 20
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(x7_float_rejects_malformed_scale PROPERTIES
  PASS_REGULAR_EXPRESSION "command_torque_scale"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
# --loop (near-1 kHz) and the reply loop's real-time options: a malformed
# or misplaced value is refused BEFORE any bus contact (no "bus:" line).
add_test(NAME x7_float_rejects_bogus_loop COMMAND x7_float --loop bogus)
set_tests_properties(x7_float_rejects_bogus_loop PROPERTIES
  PASS_REGULAR_EXPRESSION "--loop must be grid or reply, not bogus"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME x7_float_rejects_valueless_loop COMMAND x7_float --loop)
set_tests_properties(x7_float_rejects_valueless_loop PROPERTIES
  PASS_REGULAR_EXPRESSION "--loop requires a value"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME x7_float_rejects_flag_as_loop_value
  COMMAND x7_float --loop --feel 20)
set_tests_properties(x7_float_rejects_flag_as_loop_value PROPERTIES
  PASS_REGULAR_EXPRESSION "--loop requires a value"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME x7_float_rejects_rt_priority_without_reply
  COMMAND x7_float --rt-priority 80 --rt-cpu 3 20)
set_tests_properties(x7_float_rejects_rt_priority_without_reply PROPERTIES
  PASS_REGULAR_EXPRESSION "apply to --loop reply only"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME x7_float_rejects_rt_cpu_with_grid_loop
  COMMAND x7_float --loop grid --rt-cpu 3 20)
set_tests_properties(x7_float_rejects_rt_cpu_with_grid_loop PROPERTIES
  PASS_REGULAR_EXPRESSION "apply to --loop reply only"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
# The reply loop writes its console lines without ever blocking, which
# needs a terminal, a pipe, a socket or /dev/null as standard output:
# anything else (here /dev/zero, a character device that is neither a
# terminal nor /dev/null) is refused before the log or the bus is touched
# (the port is never opened).
add_test(NAME x7_float_reply_rejects_unobservable_stdout
  COMMAND bash -c "\"$0\" --config config/crane_x7_vendor_scale.toml \
--port /nonexistent-rtctrl-port --loop reply \
--log /nonexistent-rtctrl-dir/f.csv 20 >/dev/zero" $<TARGET_FILE:x7_float>
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(x7_float_reply_rejects_unobservable_stdout PROPERTIES
  PASS_REGULAR_EXPRESSION
    "refuses this standard output: .*cannot be written without blocking"
  FAIL_REGULAR_EXPRESSION "cannot open log file|error:" LABELS unit)
# A regular file is refused the same way, since a write to it can wait on
# its storage inside the control loop (pipe the output instead), and the
# refusal says so. Standard error is the test's own, so the message is
# seen; nothing reaches the file.
add_test(NAME x7_float_reply_rejects_regular_file_stdout
  COMMAND bash -c "\"$0\" --config config/crane_x7_vendor_scale.toml \
--port /nonexistent-rtctrl-port --loop reply \
--log /nonexistent-rtctrl-dir/f.csv 20 >\"$1\"; \
if [ -s \"$1\" ]; then echo 'standard output reached the file'; fi"
    $<TARGET_FILE:x7_float> ${CMAKE_BINARY_DIR}/x7_float_reply_stdout.txt
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(x7_float_reply_rejects_regular_file_stdout PROPERTIES
  PASS_REGULAR_EXPRESSION
    "refuses this standard output: standard output is a regular file.*tee"
  FAIL_REGULAR_EXPRESSION "cannot open log file|error:|reached the file"
  LABELS unit)
# util::validateRealtimePolicy: a SCHED_FIFO priority needs a dedicated
# cpu (the bounded read busy-polls), and the ranges are its.
add_test(NAME x7_float_rejects_rt_priority_without_cpu
  COMMAND x7_float --loop reply --rt-priority 80 20)
set_tests_properties(x7_float_rejects_rt_priority_without_cpu PROPERTIES
  PASS_REGULAR_EXPRESSION "requires a dedicated cpu"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME x7_float_rejects_out_of_range_rt_priority
  COMMAND x7_float --loop reply --rt-priority 100 --rt-cpu 3 20)
set_tests_properties(x7_float_rejects_out_of_range_rt_priority PROPERTIES
  PASS_REGULAR_EXPRESSION "real-time priority must be 0 \\(off\\) or 1..99"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME x7_float_rejects_malformed_rt_priority
  COMMAND x7_float --loop reply --rt-priority high --rt-cpu 3 20)
set_tests_properties(x7_float_rejects_malformed_rt_priority PROPERTIES
  PASS_REGULAR_EXPRESSION "--rt-priority: not a valid integer: high"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME x7_float_rejects_valueless_rt_cpu
  COMMAND x7_float --loop reply --rt-priority 80 --rt-cpu)
set_tests_properties(x7_float_rejects_valueless_rt_cpu PROPERTIES
  PASS_REGULAR_EXPRESSION "--rt-cpu requires a value"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
# Every pre-bus gate still holds in reply mode: the approved vendor
# calibration, then the required log (a valid reply-loop command line
# reaches it, and no real-time policy is applied before it).
add_test(NAME x7_float_reply_rejects_uncalibrated
  COMMAND x7_float --loop reply 30
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(x7_float_reply_rejects_uncalibrated PROPERTIES
  PASS_REGULAR_EXPRESSION "APPROVED vendor calibration"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME x7_float_reply_requires_log
  COMMAND x7_float --config config/crane_x7_vendor_scale.toml --loop reply
          --rt-priority 80 --rt-cpu 3 20
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(x7_float_reply_requires_log PROPERTIES
  PASS_REGULAR_EXPRESSION "--log is REQUIRED"
  FAIL_REGULAR_EXPRESSION "bus:|real-time policy refused" LABELS unit)

# x7_gravity_demo (the simplified demonstration app): CLI gates fail
# fast BEFORE any bus contact — the kt bounds in operator units (the
# config's [0.5, 1.0] scale bound expressed as effective torque
# constants), the REQUIRED exclusive log, and the reviewed duration
# bound shared with x7_float.
add_test(NAME gravity_demo_rejects_valueless_log
  COMMAND x7_gravity_demo --log)
set_tests_properties(gravity_demo_rejects_valueless_log PROPERTIES
  PASS_REGULAR_EXPRESSION "--log requires a value" LABELS unit)
add_test(NAME gravity_demo_rejects_flag_as_log_value
  COMMAND x7_gravity_demo --log --bogus)
set_tests_properties(gravity_demo_rejects_flag_as_log_value PROPERTIES
  PASS_REGULAR_EXPRESSION "--log requires a value" LABELS unit)
add_test(NAME gravity_demo_requires_log COMMAND x7_gravity_demo 5)
set_tests_properties(gravity_demo_requires_log PROPERTIES
  PASS_REGULAR_EXPRESSION "--log is REQUIRED"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME gravity_demo_rejects_existing_log
  COMMAND x7_gravity_demo --log README.md 5
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(gravity_demo_rejects_existing_log PROPERTIES
  PASS_REGULAR_EXPRESSION "already exists"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME gravity_demo_rejects_long_duration
  COMMAND x7_gravity_demo 61)
set_tests_properties(gravity_demo_rejects_long_duration PROPERTIES
  PASS_REGULAR_EXPRESSION "exceeds the reviewed"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME gravity_demo_rejects_nonpositive_duration
  COMMAND x7_gravity_demo 0)
set_tests_properties(gravity_demo_rejects_nonpositive_duration PROPERTIES
  PASS_REGULAR_EXPRESSION "must be positive"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME gravity_demo_rejects_kt_below_nominal
  COMMAND x7_gravity_demo --kt-xm430 1.5)
set_tests_properties(gravity_demo_rejects_kt_below_nominal PROPERTIES
  PASS_REGULAR_EXPRESSION "outside"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME gravity_demo_rejects_kt_above_bound
  COMMAND x7_gravity_demo --kt-xm540 8)
set_tests_properties(gravity_demo_rejects_kt_above_bound PROPERTIES
  PASS_REGULAR_EXPRESSION "outside"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME gravity_demo_rejects_valueless_kt
  COMMAND x7_gravity_demo --kt-xm430)
set_tests_properties(gravity_demo_rejects_valueless_kt PROPERTIES
  PASS_REGULAR_EXPRESSION "--kt-xm430 requires a value" LABELS unit)
add_test(NAME gravity_demo_rejects_malformed_kt
  COMMAND x7_gravity_demo --kt-xm430 nan)
set_tests_properties(gravity_demo_rejects_malformed_kt PROPERTIES
  PASS_REGULAR_EXPRESSION "invalid torque constant"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
# Reviewer directive (P1): the [0.5, 1.0] config bound is an
# electrical bound, not a validated float envelope — kt deviating
# from the approved vendor calibration requires the unmistakable
# --experimental-calibration opt-in, deviations warn in BOTH
# directions, and vendor-equal values pass without the flag. All
# before any bus contact.
add_test(NAME gravity_demo_rejects_experimental_kt_without_opt_in
  COMMAND x7_gravity_demo --kt-xm430 2.0)
set_tests_properties(gravity_demo_rejects_experimental_kt_without_opt_in
  PROPERTIES PASS_REGULAR_EXPRESSION "--experimental-calibration"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME gravity_demo_accepts_vendor_kt_without_opt_in
  COMMAND x7_gravity_demo --kt-xm430 2.20 --kt-xm540 3.60)
set_tests_properties(gravity_demo_accepts_vendor_kt_without_opt_in
  PROPERTIES PASS_REGULAR_EXPRESSION "--log is REQUIRED"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME gravity_demo_warns_hot_experimental_kt
  COMMAND x7_gravity_demo --experimental-calibration --kt-xm430 1.9)
set_tests_properties(gravity_demo_warns_hot_experimental_kt PROPERTIES
  PASS_REGULAR_EXPRESSION "HOTTER"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME gravity_demo_warns_weak_experimental_kt
  COMMAND x7_gravity_demo --experimental-calibration --kt-xm540 4.5)
set_tests_properties(gravity_demo_warns_weak_experimental_kt PROPERTIES
  PASS_REGULAR_EXPRESSION "WEAKER"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)

# x7_pose TCP targets: the CLI gates fail fast, and the preview path
# resolves IK and writes the rk_pen init file WITHOUT bus contact
# (a non-converged solve is a refusal, never a target).
add_test(NAME x7_pose_rejects_tcp_arity
  COMMAND x7_pose --tcp 0.2 0 0.3)
set_tests_properties(x7_pose_rejects_tcp_arity PROPERTIES
  PASS_REGULAR_EXPRESSION "requires 6 values"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME x7_pose_rejects_both_targets
  COMMAND x7_pose --posture config/postures/p1.toml --tcp 0 0 0.5 0 0 0)
set_tests_properties(x7_pose_rejects_both_targets PROPERTIES
  PASS_REGULAR_EXPRESSION "exclusive"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME x7_pose_requires_a_target COMMAND x7_pose)
set_tests_properties(x7_pose_requires_a_target PROPERTIES
  PASS_REGULAR_EXPRESSION "a target is required"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME x7_pose_rejects_unknown_mode
  COMMAND x7_pose --posture config/postures/p1.toml --mode current)
set_tests_properties(x7_pose_rejects_unknown_mode PROPERTIES
  PASS_REGULAR_EXPRESSION "position or current-based-position"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME x7_pose_rejects_position_effort_ceiling
  COMMAND x7_pose --posture config/postures/p1.toml
          --mode position --effort-limit-nm 2.5)
set_tests_properties(x7_pose_rejects_position_effort_ceiling PROPERTIES
  PASS_REGULAR_EXPRESSION "only valid with"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME x7_pose_rejects_excessive_cbp_effort_ceiling
  COMMAND x7_pose --posture config/postures/p1.toml
          --mode current-based-position --effort-limit-nm 4.1)
set_tests_properties(x7_pose_rejects_excessive_cbp_effort_ceiling PROPERTIES
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PASS_REGULAR_EXPRESSION "exceeds the configured limit"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME x7_pose_tcp_preview_writes_init
  COMMAND x7_pose --tcp 0.2 0 0.25 0 0 0
          --preview ${CMAKE_BINARY_DIR}/tcp_preview
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(x7_pose_tcp_preview_writes_init PROPERTIES
  PASS_REGULAR_EXPRESSION "rk_pen"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME x7_pose_posture_preview_writes_init
  COMMAND x7_pose --posture config/postures/p1.toml
          --preview ${CMAKE_BINARY_DIR}/posture_preview
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(x7_pose_posture_preview_writes_init PROPERTIES
  PASS_REGULAR_EXPRESSION "rk_pen"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME x7_pose_tcp_preview_refuses_unreachable
  COMMAND x7_pose --tcp 1.5 0 0.3 0 0 0
          --preview ${CMAKE_BINARY_DIR}/tcp_unreachable
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(x7_pose_tcp_preview_refuses_unreachable PROPERTIES
  PASS_REGULAR_EXPRESSION "did not converge"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)

# Full TCP hardware path against the PTY emulator. Model loading and IK run
# after activation, so this catches a missing command keepalive: the emulated
# 100 ms Bus Watchdog would halt the move and make shutdown incomplete.
add_test(NAME x7_pose_tcp_smoke
  COMMAND bash ${CMAKE_SOURCE_DIR}/tests/integration/x7_pose_tcp_smoke.sh
          $<TARGET_FILE:dxl_emu> $<TARGET_FILE:x7_pose>
          ${CMAKE_BINARY_DIR}/x7_pose_tcp_smoke
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(x7_pose_tcp_smoke PROPERTIES
  LABELS integration TIMEOUT 25)

# End-to-end x7_gravity_demo over the pty emulator: startup and log
# contract with the default (vendor) constants, the custom-kt header
# derivation, and the ENTER early-stop.
add_test(NAME gravity_demo_smoke
  COMMAND bash ${CMAKE_SOURCE_DIR}/tests/integration/gravity_demo_smoke.sh
          $<TARGET_FILE:dxl_emu> $<TARGET_FILE:x7_gravity_demo>
          ${CMAKE_BINARY_DIR}/gravity_demo_smoke
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(gravity_demo_smoke PROPERTIES LABELS integration)

# End-to-end log validation over the pty emulator: structure, event
# semantics, and produced rows (check_float_log.py).
add_test(NAME x7_float_log_smoke
  COMMAND bash ${CMAKE_SOURCE_DIR}/tests/integration/float_log_smoke.sh
          $<TARGET_FILE:dxl_emu> $<TARGET_FILE:x7_float>
          ${CMAKE_BINARY_DIR}/float_log_smoke
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(x7_float_log_smoke PROPERTIES LABELS integration)

# x7_float --loop reply (near-1 kHz) over the pty emulator: the
# reply-paced loop end to end, its log in check_float_log.py's reply mode
# (and refused as 100 Hz evidence), rate_limits.py on it (through uv: the
# build-local cache keeps the test hermetic), the marker timeout, a stale
# ENTER that never counts, stalled console readers (pipe, full pipe), and
# a terminal that resumes reading only after the app has exited.
# RUN_SERIAL: the loop keeps its 1 kHz limits here (a reply later than
# 3 ms is a failed read; 10 ms without fresh feedback stops the run),
# which the normally scheduled emulator meets only without the parallel
# suite's load (observed 2026-11-28 under ctest -j 8 with a 5 ms read
# budget: one lost reply and its retry made a 10.0 ms interval, and the
# run stopped as designed). The test runs alone rather than with any
# limit widened.
# Labelled `slow` (see the note at the x7_pd tests below): a shared CI
# runner cannot keep these limits either (2026-12-13: a 5.8 ms stall of
# the runner cost one read, where the test demands none), and CI runs
# without RTCTRL_SLOW_TESTS.
add_test(NAME x7_float_reply_smoke
  COMMAND bash ${CMAKE_SOURCE_DIR}/tests/integration/slow_gate.sh
    ${CMAKE_COMMAND} -E env
    UV_CACHE_DIR=${CMAKE_BINARY_DIR}/uv-cache
    bash ${CMAKE_SOURCE_DIR}/tests/integration/float_reply_smoke.sh
      $<TARGET_FILE:dxl_emu> $<TARGET_FILE:x7_float>
      $<TARGET_FILE:dxl_inspect> ${CMAKE_BINARY_DIR}/float_reply_smoke)
set_tests_properties(x7_float_reply_smoke PROPERTIES
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PASS_REGULAR_EXPRESSION "float reply smoke OK"
  RUN_SERIAL TRUE
  SKIP_REGULAR_EXPRESSION "SLOW TEST SKIPPED"
  LABELS "integration;slow")

# examples/x7_float_1khz (a program of one's own on the reply-paced 1 kHz
# loop: arm::CurrentSession, the 1 kHz preset, arm::runReplyPaced, the
# motion stop, the stop signal, the key reader and arm::CycleLog) over the
# pty emulator: the refusals before the bus, a float ended by the time, by
# ENTER and by SIGINT, and the motion stop on a carried wrist. About 20 s.
# RUN_SERIAL, and labelled `slow`, for the reasons x7_float_reply_smoke's is.
add_test(NAME x7_float_1khz_example_smoke
  COMMAND bash ${CMAKE_SOURCE_DIR}/tests/integration/slow_gate.sh
    bash ${CMAKE_SOURCE_DIR}/tests/integration/float_1khz_example_smoke.sh
          $<TARGET_FILE:dxl_emu> $<TARGET_FILE:x7_float_1khz>
          $<TARGET_FILE:dxl_inspect>
          ${CMAKE_BINARY_DIR}/float_1khz_example_smoke)
set_tests_properties(x7_float_1khz_example_smoke PROPERTIES
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PASS_REGULAR_EXPRESSION "float 1 kHz example smoke OK"
  RUN_SERIAL TRUE
  SKIP_REGULAR_EXPRESSION "SLOW TEST SKIPPED"
  LABELS "integration;slow")

# x7_pd (a joint PD on x7_float's skeleton) over the pty emulator, one
# script for both loops: a hold ended by the operator, a move whose window
# completes, the marker timeout, a motion refused for lack of room at the
# anchor, a wrist carried 30 degrees before the release (a second emulator,
# dxl_emu --ramp), the motion stop by displacement and by speed (a floating
# joint carried after the release, a fresh emulator each), tampered logs
# that check_float_log.py --pd refuses, every float mode refusing a PD log;
# on the grid loop the option refusals before any bus contact, on the reply
# loop the elbow (hold and move) and rate_limits.py reading the PD logs
# (through uv, as the float's reply smoke). The reply mode also covers the
# elbow's candidate A (--level A): its selection, deferred engagement and
# ramp, its 1.0 Nm cap both ways with the elbow's gravity term positive and
# negative and the limiter leaving the totals alone, its motion stop and its
# normal end. The reply mode also covers candidate A following a recorded
# motion (--track): completed, NOT ARRIVED, TRACK LOST in the motion and in
# the home move, refused at the marker (outside the soft limits, a window
# too short), refused right after the activation (the servo's limit leaving
# less than 10 degrees of clearance: exit 1, never in current mode) and the
# speed stop; every track log accepted by check_float_log.py --pd and read
# by pd_phases.py and pd_track.py (through uv) with its outcome, and
# tampered copies of the completed one refused. The reply
# loop's test is RUN_SERIAL for the reason x7_float_reply_smoke's is.
#
# The six tests that run a program end to end at the reply-paced loop's
# 1 kHz limits carry the label `slow` and run only on request
# (tests/integration/slow_gate.sh: RTCTRL_SLOW_TESTS=1): the four long
# x7_pd tests below (reply, joints, all, breakaway), which took 24.5 of the
# suite's 27 minutes (2026-12-10), each alone, and the two float tests
# above (x7_float_reply_smoke, x7_float_1khz_example_smoke, since
# 2026-12-13). A plain ctest run reports them as skipped, and so does CI.
# They are the only tests that run x7_pd, x7_float --loop reply and the
# example end to end at those limits, so a change to the PD app, the float
# app, the example or the session code it starts with, JointPd, the
# reply-paced loop, the hardware layer, the emulator or the log checker
# runs them, and so does the full suite before a merge or an operator
# build.
add_test(NAME x7_pd_log_smoke
  COMMAND bash ${CMAKE_SOURCE_DIR}/tests/integration/pd_smoke.sh grid
          $<TARGET_FILE:dxl_emu> $<TARGET_FILE:x7_pd> $<TARGET_FILE:x7_float>
          $<TARGET_FILE:dxl_inspect> ${CMAKE_BINARY_DIR}/pd_log_smoke)
set_tests_properties(x7_pd_log_smoke PROPERTIES
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PASS_REGULAR_EXPRESSION "pd smoke OK \\(grid\\)"
  LABELS integration)
add_test(NAME x7_pd_reply_smoke
  COMMAND bash ${CMAKE_SOURCE_DIR}/tests/integration/slow_gate.sh
    ${CMAKE_COMMAND} -E env
    UV_CACHE_DIR=${CMAKE_BINARY_DIR}/uv-cache
    bash ${CMAKE_SOURCE_DIR}/tests/integration/pd_smoke.sh reply
      $<TARGET_FILE:dxl_emu> $<TARGET_FILE:x7_pd> $<TARGET_FILE:x7_float>
      $<TARGET_FILE:dxl_inspect> ${CMAKE_BINARY_DIR}/pd_reply_smoke)
set_tests_properties(x7_pd_reply_smoke PROPERTIES
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PASS_REGULAR_EXPRESSION "pd smoke OK \\(reply\\)"
  RUN_SERIAL TRUE
  SKIP_REGULAR_EXPRESSION "SLOW TEST SKIPPED"
  LABELS "integration;slow")
# The joints mode: candidate A on every arm joint but the elbow (x7_pd
# --joint pan, tilt, twist, forearm, flex or wrist --level A), on the reply
# loop, each run on a fresh emulator: per joint a hold, a positive step
# and a track of a small motion of its own column (COMPLETED), the
# console naming the joint and the log carrying its table's figures; one
# track NOT ARRIVED (the tilt); every log accepted by check_float_log.py
# --pd and read by pd_phases.py and pd_hold.py, pd_step.py or pd_track.py
# (through uv), and tampered copies of the forearm's refused, each for its
# own reason; on the pan also a hold and a track with x7_pd --gains (the
# joint's own gains, gains=own) and tampered copies of those; on the tilt
# the step with x7_pd --lift-only from two recorded release postures
# (forward: taken; backward: refused, the reading and the gravity term
# printed), two steps set as lifts but dropped at their time as not a lift
# (dxl_emu --ramp: the tilt carried one count to zero, and the twist
# swinging the forearm behind the tilt's axis), tampered copies of those
# and the "# pd_lift:" line's boundary. RUN_SERIAL as the reply smoke.
add_test(NAME x7_pd_joints_smoke
  COMMAND bash ${CMAKE_SOURCE_DIR}/tests/integration/slow_gate.sh
    ${CMAKE_COMMAND} -E env
    UV_CACHE_DIR=${CMAKE_BINARY_DIR}/uv-cache
    bash ${CMAKE_SOURCE_DIR}/tests/integration/pd_smoke.sh joints
      $<TARGET_FILE:dxl_emu> $<TARGET_FILE:x7_pd> $<TARGET_FILE:x7_float>
      $<TARGET_FILE:dxl_inspect> ${CMAKE_BINARY_DIR}/pd_joints_smoke)
set_tests_properties(x7_pd_joints_smoke PROPERTIES
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PASS_REGULAR_EXPRESSION "pd smoke OK \\(joints\\)"
  RUN_SERIAL TRUE
  SKIP_REGULAR_EXPRESSION "SLOW TEST SKIPPED"
  LABELS "integration;slow")
# x7_pd --joint all (phase W of pd_smoke.sh) over the pty emulator, reply
# loop only: the refusals before the bus, a hold of every arm joint, a
# quiet track of every joint's column with --gains on five joints, the same
# NOT ARRIVED on the tilt, and the stall watch (TRACK STALLED on the tilt
# and on the wrist flex during the motion, on the elbow during the home
# move, and NOT ARRIVED where that comes first), and the swapped pair (two
# motions with alike column figures); each log checked by the script itself
# and by check_float_log.py --pd (a track's against its recorded motion,
# --track-motion), and tampered copies refused by the latter with the joint
# or the key at fault named, the swapped pair by the replay alone.
# RUN_SERIAL as the reply smoke.
add_test(NAME x7_pd_all_smoke
  COMMAND bash ${CMAKE_SOURCE_DIR}/tests/integration/slow_gate.sh
    ${CMAKE_COMMAND} -E env
    UV_CACHE_DIR=${CMAKE_BINARY_DIR}/uv-cache
    bash ${CMAKE_SOURCE_DIR}/tests/integration/pd_smoke.sh all
      $<TARGET_FILE:dxl_emu> $<TARGET_FILE:x7_pd> $<TARGET_FILE:x7_float>
      $<TARGET_FILE:dxl_inspect> ${CMAKE_BINARY_DIR}/pd_all_smoke)
set_tests_properties(x7_pd_all_smoke PROPERTIES
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PASS_REGULAR_EXPRESSION "pd smoke OK \\(all\\)"
  RUN_SERIAL TRUE
  SKIP_REGULAR_EXPRESSION "SLOW TEST SKIPPED"
  LABELS "integration;slow")
# x7_pd --joint elbow --breakaway (the breakaway probe) over the pty
# emulator, reply loop only: the run's ceiling (the 0.6 Nm default, 0.1,
# the 2.0 Nm maximum, a request above it capped), onset both ways, reverse,
# another
# joint, not still, the elbow's own 5-degree motion stop, the limiter's
# clamp ending the probe (a lowered Current Limit register), positions
# exactly on the ties of the comparisons in encoder counts (the elbow 2.5
# counts and the forearm twist 6.5 counts from a half-count still position),
# the upper-arm twist's own limit (12 counts near zero: a 10-count creep
# that the staircase goes on past, recorded where the earlier 6 would have
# ended it, and 14 counts ending it; 6 counts with its still position
# outside 10 degrees), the servos' temperatures line, tampered logs
# check_float_log.py --pd refuses, the earlier formats it still accepts,
# the option refusals, and rate_limits.py and pd_phases.py reading probe
# logs (through uv). RUN_SERIAL for the reason x7_float_reply_smoke's is.
add_test(NAME x7_pd_breakaway_smoke
  COMMAND bash ${CMAKE_SOURCE_DIR}/tests/integration/slow_gate.sh
    ${CMAKE_COMMAND} -E env
    UV_CACHE_DIR=${CMAKE_BINARY_DIR}/uv-cache
    bash ${CMAKE_SOURCE_DIR}/tests/integration/breakaway_smoke.sh reply
      $<TARGET_FILE:dxl_emu> $<TARGET_FILE:x7_pd> $<TARGET_FILE:x7_float>
      $<TARGET_FILE:dxl_inspect> ${CMAKE_BINARY_DIR}/breakaway_smoke)
set_tests_properties(x7_pd_breakaway_smoke PROPERTIES
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PASS_REGULAR_EXPRESSION "breakaway smoke OK \\(reply\\)"
  RUN_SERIAL TRUE
  SKIP_REGULAR_EXPRESSION "SLOW TEST SKIPPED"
  LABELS "integration;slow")

add_test(NAME x7_teach_smoke
  COMMAND bash ${CMAKE_SOURCE_DIR}/tests/integration/teach_smoke.sh
          $<TARGET_FILE:dxl_emu> $<TARGET_FILE:x7_teach>
          $<TARGET_FILE:dxl_inspect>
          ${CMAKE_SOURCE_DIR}/config/teach_example.toml
          ${CMAKE_BINARY_DIR}/teach_smoke)
set_tests_properties(x7_teach_smoke PROPERTIES
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PASS_REGULAR_EXPRESSION "x7_teach emulator workflow OK"
  LABELS integration)

add_test(NAME x7_bus_timing_smoke
  COMMAND bash ${CMAKE_SOURCE_DIR}/tests/integration/bus_timing_smoke.sh
          $<TARGET_FILE:dxl_emu> $<TARGET_FILE:x7_bus_timing>
          $<TARGET_FILE:dxl_inspect>
          ${CMAKE_BINARY_DIR}/bus_timing_smoke)
set_tests_properties(x7_bus_timing_smoke PROPERTIES
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PASS_REGULAR_EXPRESSION "bus timing probe OK"
  LABELS integration)

# The E1 session scripts (tools/e1_prod.sh, tools/e1_cal.sh) over the
# emulator; they call timing_summary.py through uv, so the build-local uv
# cache keeps the test hermetic.
add_test(NAME e1_session_scripts_smoke
  COMMAND ${CMAKE_COMMAND} -E env
    UV_CACHE_DIR=${CMAKE_BINARY_DIR}/uv-cache
    bash ${CMAKE_SOURCE_DIR}/tests/integration/e1_scripts_smoke.sh
      $<TARGET_FILE:dxl_emu> $<TARGET_FILE:x7_bus_timing>
      ${CMAKE_BINARY_DIR}/e1_scripts_smoke $<TARGET_FILE:dxl_inspect>)
set_tests_properties(e1_session_scripts_smoke PROPERTIES
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PASS_REGULAR_EXPRESSION "e1 session scripts OK"
  LABELS integration)

add_test(NAME x7_follow_timing_log_smoke
  COMMAND bash ${CMAKE_SOURCE_DIR}/tests/integration/follow_timing_smoke.sh
          $<TARGET_FILE:dxl_emu> $<TARGET_FILE:x7_follow>
          $<TARGET_FILE:x7_plan_ptp> ${CMAKE_SOURCE_DIR}
          ${CMAKE_BINARY_DIR}/follow_timing_smoke)
set_tests_properties(x7_follow_timing_log_smoke PROPERTIES
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PASS_REGULAR_EXPRESSION "follow timing log OK"
  LABELS integration)

add_test(NAME x7_track_timing_log_smoke
  COMMAND bash ${CMAKE_SOURCE_DIR}/tests/integration/track_timing_smoke.sh
          $<TARGET_FILE:dxl_emu> $<TARGET_FILE:x7_track>
          $<TARGET_FILE:x7_plan_ptp> ${CMAKE_SOURCE_DIR}
          ${CMAKE_BINARY_DIR}/track_timing_smoke)
set_tests_properties(x7_track_timing_log_smoke PROPERTIES
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PASS_REGULAR_EXPRESSION "track timing log OK"
  LABELS integration)

add_test(NAME x7_follow_posture_smoke
  COMMAND bash ${CMAKE_SOURCE_DIR}/tests/integration/follow_posture_smoke.sh
          $<TARGET_FILE:dxl_emu> $<TARGET_FILE:x7_follow>
          $<TARGET_FILE:x7_plan_ptp> ${CMAKE_SOURCE_DIR}
          ${CMAKE_BINARY_DIR}/follow_posture_smoke)
set_tests_properties(x7_follow_posture_smoke PROPERTIES
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PASS_REGULAR_EXPRESSION "follow posture references OK"
  LABELS integration)

# Hardware x7_follow with a learned command offset over the pty emulator:
# zero and nonzero offset runs complete, x7_follow_learn learns from the
# hardware log, and an over-limit offset is refused before the bus line.
# x7_follow only ever gets --port with this script's emulator link.
add_test(NAME x7_follow_offset_emulator_smoke
  COMMAND bash ${CMAKE_SOURCE_DIR}/tests/integration/follow_offset_emulator_smoke.sh
          $<TARGET_FILE:dxl_emu> $<TARGET_FILE:x7_follow>
          $<TARGET_FILE:x7_plan_ptp> $<TARGET_FILE:x7_follow_learn>
          ${CMAKE_SOURCE_DIR}/config/ptp_example.toml
          ${CMAKE_SOURCE_DIR}/models/crane_x7/crane_x7.ztk
          ${CMAKE_SOURCE_DIR}/config/crane_x7.toml
          ${CMAKE_BINARY_DIR}/follow_offset_emulator_smoke)
set_tests_properties(x7_follow_offset_emulator_smoke PROPERTIES
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PASS_REGULAR_EXPRESSION "follow offset emulator smoke OK"
  FAIL_REGULAR_EXPRESSION "ttyUSB"
  LABELS integration)

# Functional only: the benchmark runs and reports every controller. Its
# timings describe the CI host and are never asserted.
add_test(NAME x7_controller_bench_runs
  COMMAND x7_controller_bench --iterations 200)
set_tests_properties(x7_controller_bench_runs PROPERTIES
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
  PASS_REGULAR_EXPRESSION "computed_torque +n=200"
  LABELS integration)

# x7_ct_mass_error seed CLI contract: uint64 parsed exactly — bad
# seeds rejected, the maximum accepted, 2^53 vs 2^53+1 distinct.
add_test(NAME x7_ct_mass_error_cli
  COMMAND bash ${CMAKE_SOURCE_DIR}/tests/integration/ct_mass_error_cli.sh
          $<TARGET_FILE:x7_ct_mass_error>
          ${CMAKE_BINARY_DIR}/ct_mass_error_cli
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(x7_ct_mass_error_cli PROPERTIES LABELS integration)

# x7_wave --zvs: the commanded reference exports as a playable
# 9-coordinate sequence over the pty emulator.
add_test(NAME x7_wave_zvs_smoke
  COMMAND bash ${CMAKE_SOURCE_DIR}/tests/integration/wave_zvs_smoke.sh
          $<TARGET_FILE:dxl_emu> $<TARGET_FILE:x7_wave>
          ${CMAKE_BINARY_DIR}/wave_zvs_smoke
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(x7_wave_zvs_smoke PROPERTIES LABELS integration)

# EFL study smoke: one held-out case end-to-end. --case output must
# declare itself NONCANONICAL — only the complete unfiltered matrix
# from a clean tree may be promoted to data/efl_study/results.json.
add_test(NAME x7_efl_study_smoke
  COMMAND x7_efl_study --case F4 --out ${CMAKE_BINARY_DIR}/efl_smoke
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(x7_efl_study_smoke PROPERTIES
  PASS_REGULAR_EXPRESSION "NONCANONICAL" LABELS integration)
# The simulation-only Slotine and Li study (x7_adaptive_follow_study), one
# short case: the PTP example reference planned into the run directory,
# two passes of the proper form on the servo-like simulation, and every
# output written. The study binary has no bus code.
add_test(NAME x7_adaptive_follow_study_smoke
  COMMAND bash -c "set -eu; mkdir -p \"$2\"; \"$0\" --config config/ptp_example.toml --output \"$2/reference.zvs\" --no-diagnostics >/dev/null; \"$1\" --config config/follow_sim_servo_like.toml --reference \"$2/reference.zvs\" --form proper --lambda 2 --gamma 0.5 --passes 2 --out \"$2/out\"; for f in summary.csv weights.csv regressor_scale.csv last_pass.csv settings.txt; do test -s \"$2/out/$f\"; done; test $(wc -l < \"$2/out/summary.csv\") -eq 3"
          $<TARGET_FILE:x7_plan_ptp> $<TARGET_FILE:x7_adaptive_follow_study>
          ${CMAKE_BINARY_DIR}/adaptive_follow_smoke
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(x7_adaptive_follow_study_smoke PROPERTIES
  PASS_REGULAR_EXPRESSION "adaptive follow study: 2 passes, completed"
  FAIL_REGULAR_EXPRESSION "bus:"
  LABELS integration)
# ...and the JSON itself must be well-formed, explicitly noncanonical,
# and schema-complete (review finding: the stdout regex alone would
# pass on malformed output).
add_test(NAME x7_efl_study_smoke_json
  COMMAND python3 ${CMAKE_SOURCE_DIR}/tests/integration/efl_smoke_check.py
          ${CMAKE_BINARY_DIR}/efl_smoke/results.json)
set_tests_properties(x7_efl_study_smoke_json PROPERTIES
  DEPENDS x7_efl_study_smoke LABELS integration)
# --zvs writes one rk_anim motion file per SimArm-based run (passive
# logging). 14 = the 13 development-grid runs plus R1's PRACTICAL cell
# (the acceleration-domain R1 cells are not-run under the recorded
# no-surviving-candidate outcome; the TwoMassArm screens never emit).
add_test(NAME x7_efl_study_zvs_smoke
  COMMAND x7_efl_study --case R1 --zvs
          --out ${CMAKE_BINARY_DIR}/efl_zvs_smoke
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(x7_efl_study_zvs_smoke PROPERTIES
  PASS_REGULAR_EXPRESSION "zvs motion files: 14" LABELS integration)

# Feel-mode operator-safety gates (review findings): duration bounded
# to 60 s, and the known-failed all-1.0 configuration refused — both
# BEFORE any bus contact.
add_test(NAME x7_float_rejects_long_feel COMMAND x7_float --feel 90)
set_tests_properties(x7_float_rejects_long_feel PROPERTIES
  PASS_REGULAR_EXPRESSION "exceeds the reviewed"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
# ...and the bound is GLOBAL: a huge acceptance duration must not
# reach the runner's floating-to-long cycle conversion (review
# finding).
add_test(NAME x7_float_rejects_long_acceptance COMMAND x7_float 100000)
set_tests_properties(x7_float_rejects_long_acceptance PROPERTIES
  PASS_REGULAR_EXPRESSION "exceeds the reviewed"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
add_test(NAME x7_float_rejects_uncalibrated_feel
  COMMAND x7_float --feel 30
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(x7_float_rejects_uncalibrated_feel PROPERTIES
  PASS_REGULAR_EXPRESSION "APPROVED vendor calibration"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
# near-1 scales pass Config validation but are effectively the failed
# calibration — feel mode requires the EXACT approved vector (review
# finding: a '< 1.0' gate accepted 0.999).
add_test(NAME x7_float_rejects_near_one_feel
  COMMAND x7_float --config tests/data/crane_x7_near_one_scale.toml
          --feel 30
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(x7_float_rejects_near_one_feel PROPERTIES
  PASS_REGULAR_EXPRESSION "APPROVED vendor calibration"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)
# Since the 2026-07-31 un-parking decision the vendor-calibration
# gate is MODE-INDEPENDENT: default-scale adoption was declined, so
# the repo default config (all-1.0, the known-failed float
# configuration) must be refused in acceptance mode too — before any
# bus contact.
add_test(NAME x7_float_rejects_uncalibrated_acceptance
  COMMAND x7_float 30
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(x7_float_rejects_uncalibrated_acceptance PROPERTIES
  PASS_REGULAR_EXPRESSION "APPROVED vendor calibration"
  FAIL_REGULAR_EXPRESSION "bus:" LABELS unit)

# The installed package used from outside the repository: this build tree
# installed into a fresh prefix (then moved), and tests/packaging/consumer
# configured against that prefix alone, built and run (it opens no port).
# Assumes the tree is built: the install takes the built library.
add_test(NAME packaging_consumer_check
  COMMAND bash ${CMAKE_SOURCE_DIR}/tests/packaging/consumer_check.sh
          ${CMAKE_BINARY_DIR} ${CMAKE_BINARY_DIR}/packaging_consumer_check
  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})
set_tests_properties(packaging_consumer_check PROPERTIES
  ENVIRONMENT "CMAKE=${CMAKE_COMMAND}"
  PASS_REGULAR_EXPRESSION "packaging consumer check OK"
  LABELS integration)
