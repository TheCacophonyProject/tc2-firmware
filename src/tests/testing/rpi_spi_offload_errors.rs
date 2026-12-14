use crate::tests::helpers::{
    ConfigBuilder, last_shutdown_recording_is_within_4_mins_of,
    last_startup_recording_is_within_2_mins_of, next_or_current_thermal_window,
    num_audio_recordings_offloaded, num_audio_recordings_stored_in_flash,
    num_thermal_recordings_offloaded, offloaded_event_count, simulate_camera_with_config,
    startup_and_shutdown_recordings_made, test_start_and_end_time,
    test_start_and_end_time_with_min_duration,
};
use crate::tests::mocks::fake_rpi_event_logger::LoggerEventKind;
use crate::tests::test_state::test_global_state::TEST_SIM_STATE;
use chrono::Duration;
use test_log::test;

#[test]
fn file_offload_errors_short_fixed_window() {
    // Cptv files to loop through for testing.
    let cptv_files = Some(vec![String::from("./test-fixtures/cat-trigger.cptv")]);
    let config = ConfigBuilder::new()
        .low_power_mode()
        .audio_disabled()
        .custom_recording_window("10:00", "11:00")
        .build();
    let (start_time, end_time) =
        test_start_and_end_time_with_min_duration(&config, Duration::hours(3));
    let thermal_window = next_or_current_thermal_window(&config);
    TEST_SIM_STATE.with(|s| {
        // Force offload responses from the rpi to fail on a given restart iteration,
        // and make sure they resume on the next.
        s.borrow_mut().offloads_fail_on_restart_iteration = Some(4);
    });
    simulate_camera_with_config(config, start_time, end_time, None, cptv_files);
    TEST_SIM_STATE.with(|state| {
        let state = state.borrow();
        assert!(startup_and_shutdown_recordings_made(&state.files_offloaded));
        assert!(last_startup_recording_is_within_2_mins_of(
            &state.files_offloaded,
            thermal_window.0
        ));
        assert!(last_shutdown_recording_is_within_4_mins_of(
            &state.files_offloaded,
            thermal_window.1
        ));
        assert_eq!(2, num_thermal_recordings_offloaded(&state.files_offloaded));
        assert_eq!(0, num_audio_recordings_offloaded(&state.files_offloaded));
        assert_eq!(
            0,
            num_audio_recordings_stored_in_flash(&state.flash_backing_storage)
        );
        assert_eq!(
            1,
            offloaded_event_count(&state.events_offloaded, LoggerEventKind::FileOffloadFailed)
        );
    });
}

#[test]
fn file_offload_errors_always_on() {
    // Cptv files to loop through for testing.
    let cptv_files = Some(vec![String::from("./test-fixtures/cat-trigger.cptv")]);
    let config = ConfigBuilder::new()
        .low_power_mode()
        .audio_disabled()
        .always_on()
        .build();
    let (start_time, end_time) = test_start_and_end_time(&config);
    let thermal_window = next_or_current_thermal_window(&config);
    TEST_SIM_STATE.with(|s| {
        // Force offload responses from the rpi to fail on a given restart iteration,
        // and make sure they resume on the next.
        // NOTE: Iteration #3 is the restart at the end of the second 24hr window.
        s.borrow_mut().offloads_fail_on_restart_iteration = Some(3);
    });
    simulate_camera_with_config(config, start_time, end_time, None, cptv_files);
    TEST_SIM_STATE.with(|state| {
        let state = state.borrow();
        assert!(startup_and_shutdown_recordings_made(&state.files_offloaded));
        assert!(last_startup_recording_is_within_2_mins_of(
            &state.files_offloaded,
            thermal_window.0
        ));
        assert!(last_shutdown_recording_is_within_4_mins_of(
            &state.files_offloaded,
            thermal_window.1
        ));
        assert_eq!(4, num_thermal_recordings_offloaded(&state.files_offloaded));
        assert_eq!(0, num_audio_recordings_offloaded(&state.files_offloaded));
        assert_eq!(
            0,
            num_audio_recordings_stored_in_flash(&state.flash_backing_storage)
        );
        assert_eq!(
            1,
            offloaded_event_count(&state.events_offloaded, LoggerEventKind::FileOffloadFailed)
        );
    });
}
