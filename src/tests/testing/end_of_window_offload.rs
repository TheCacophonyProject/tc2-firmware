use crate::tests::helpers::{
    ConfigBuilder, next_or_current_thermal_window, num_thermal_recordings_offloaded,
    num_thermal_recordings_stored_in_flash, offloaded_event_count, simulate_camera_with_config,
    test_start_and_end_time,
};
use crate::tests::mocks::fake_rpi_event_logger::{FileType, LoggerEventKind};
use crate::tests::test_state::test_global_state::TEST_SIM_STATE;
use chrono::Duration;
use test_log::test;

/// Previously, the end of the thermal window was only detected (for offloading) by the
/// presence of a shutdown status recording on the flash.  If the shutdown status recording
/// was missed, e.g. because a motion recording ran past the end of the window, the window's
/// recordings were left on the flash until the 24hr fallback offload, potentially into the
/// next recording window.
///
/// Here motion keeps triggering from a few minutes before the end of the window until a few
/// minutes after it, so the recording runs past the 2-minute grace period for making the
/// shutdown status recording, and no shutdown status recording is made.
/// The recordings should still be offloaded shortly after the window ends.
#[test]
fn recordings_offloaded_at_end_of_window_without_shutdown_status_recording() {
    let cptv_files = Some(vec![String::from("./test-fixtures/cat-trigger.cptv")]);
    let config = ConfigBuilder::new()
        .low_power_mode()
        .audio_disabled()
        .fixed_recording_window()
        .build();
    let (start_time, end_time) = test_start_and_end_time(&config);
    let thermal_window = next_or_current_thermal_window(&config);
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let window_length_mins = (thermal_window.1 - thermal_window.0).num_minutes() as u32;
    // Continuous motion from 3 minutes before the end of the window until 4 minutes after it.
    // A recording starts ~3 minutes before the window end, and the cat is still in frame when
    // the motion stops, so the recording continues until its 10-minute max length, well past
    // the 2-minute grace period for making the shutdown status recording.
    let thermal_trigger_offsets =
        Some((window_length_mins - 3..=window_length_mins + 3).collect::<Vec<u32>>());
    TEST_SIM_STATE.with(|s| {
        // Continuous motion, rather than one short clip per trigger minute: the cat stays in
        // frame for the first ~30 frames of the clip.
        s.borrow_mut()
            .loop_first_n_cptv_frames_during_thermal_triggers = Some(25);
    });
    simulate_camera_with_config(
        config,
        start_time,
        end_time,
        thermal_trigger_offsets,
        cptv_files,
    );
    TEST_SIM_STATE.with(|state| {
        let state = state.borrow();
        for file in &state.files_offloaded {
            log::info!("{:?}", file);
        }
        // The motion recording ran past the end of the window, so there was no shutdown
        // status recording.
        assert!(
            !state
                .files_offloaded
                .iter()
                .any(|file| file.file_type == FileType::CptvShutdown),
            "Expected the shutdown status recording to be missed"
        );
        assert!(
            state
                .files_offloaded
                .iter()
                .any(|file| file.file_type == FileType::CptvStartup)
        );
        assert!(
            state
                .files_offloaded
                .iter()
                .any(|file| file.file_type == FileType::CptvScheduled)
        );
        // Everything was offloaded, and nothing was left on the flash.
        assert_eq!(
            0,
            num_thermal_recordings_stored_in_flash(&state.flash_backing_storage)
        );
        // ...and it was offloaded soon after the window ended.
        for file in &state.files_offloaded {
            assert!(
                file.offloaded_at <= thermal_window.1 + Duration::minutes(15),
                "Expected {:?} to be offloaded within 15 mins of the window end",
                file
            );
        }
    });
}

/// When offloading at the end of the window, files are offloaded newest first, and each file
/// is erased from the flash once it has been offloaded.  So the shutdown status recording is
/// offloaded and erased first.  If a later file then fails to offload, the shutdown status
/// recording is no longer on the flash when we restart to retry, so previously the end of the
/// window wasn't detected and the remaining files were left on the flash.
///
/// The remaining files should be offloaded on the next restart.
#[test]
fn end_of_window_offload_retried_after_failure_once_shutdown_status_recording_offloaded() {
    let cptv_files = Some(vec![String::from("./test-fixtures/cat-trigger.cptv")]);
    let config = ConfigBuilder::new()
        .low_power_mode()
        .audio_disabled()
        .fixed_recording_window()
        .build();
    let (start_time, end_time) = test_start_and_end_time(&config);
    let thermal_window = next_or_current_thermal_window(&config);
    // Some motion recordings during the window.
    let thermal_trigger_offsets = Some(vec![60, 180, 300]);
    TEST_SIM_STATE.with(|s| {
        // Offload the first file (the shutdown status recording), then fail.
        s.borrow_mut().offloads_fail_after_n_files = Some(1);
    });
    simulate_camera_with_config(
        config,
        start_time,
        end_time,
        thermal_trigger_offsets,
        cptv_files,
    );
    TEST_SIM_STATE.with(|state| {
        let state = state.borrow();
        for file in &state.files_offloaded {
            log::info!("{:?}", file);
        }
        // The offload did fail part way through, after the shutdown status recording.
        assert!(
            state
                .offloads_failed_after_n_files_on_restart_iteration
                .is_some()
        );
        assert_eq!(
            FileType::CptvShutdown,
            state.files_offloaded.first().unwrap().file_type
        );
        // The remaining files were retried: startup + 3 motion recordings + shutdown,
        // each offloaded once, and nothing was left on the flash.
        assert_eq!(
            0,
            num_thermal_recordings_stored_in_flash(&state.flash_backing_storage)
        );
        assert_eq!(5, num_thermal_recordings_offloaded(&state.files_offloaded));
        assert_eq!(
            1,
            offloaded_event_count(&state.events_offloaded, LoggerEventKind::FileOffloadFailed)
        );
        // The retry happened straight away, not at the next 24hr fallback offload.
        for file in &state.files_offloaded {
            assert!(
                file.offloaded_at <= thermal_window.1 + Duration::minutes(15),
                "Expected {:?} to be offloaded within 15 mins of the window end",
                file
            );
        }
    });
}
