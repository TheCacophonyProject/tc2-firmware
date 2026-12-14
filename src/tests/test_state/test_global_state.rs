extern crate std;

use crate::attiny_rtc_i2c::{CameraState, Tc2AgentState, tc2_agent_state};
use crate::device_config::DeviceConfig as FirmwareDeviceConfig;
use crate::ext_spi_transfers::RPI_RETURN_PAYLOAD_LENGTH;
use crate::formatted_time::FormattedNZTime;
use crate::onboard_flash::{BlockIndex, PageIndex};
use crate::tests::mocks::fake_rpi_device_config::DeviceConfig;
use crate::tests::mocks::fake_rpi_event_logger::{FileType, LoggerEvent};
use crate::tests::mocks::fake_rpi_recording_state::RecordingState;
use crate::tests::mocks::fake_shared_spi::{StorageBlock, StoragePage};
use chrono::{DateTime, Utc};
use codec::decode::CptvFrame;
use std::cell::RefCell;
use std::time::Instant;
use std::vec;
use std::vec::Vec;

const POWER_ON_TIME_SECONDS: u8 = 5;
const POWER_OFF_TIME_SECONDS: u8 = 1;

pub struct RtcAlarm {
    pub minutes: u8,
    pub(crate) hours: u8,
    pub(crate) day: u8,
    pub(crate) weekday_alarm_mode: u8,
    pub enabled: u8,
}

impl RtcAlarm {
    pub fn is_initialised(&self) -> bool {
        !(self.minutes == 0
            && self.hours == 0
            && self.day == 0
            && self.weekday_alarm_mode == 0
            && self.enabled == 0)
    }

    pub fn already_triggered(&self) -> bool {
        self.enabled & 0b0000_1000 == 0b0000_1000
    }
}

pub struct SimState {
    pub(crate) used: bool,
    pub(crate) powering_on_time: DateTime<Utc>,
    pub(crate) current_time: DateTime<Utc>,
    pub(crate) last_frame: Option<CptvFrame>,
    pub(crate) frame_num: u32,
    pub(crate) expected_attiny_firmware_version: u8,
    pub(crate) camera_state: CameraState,
    pub(crate) attiny_power_ctrl_state: u8,
    pub(crate) attiny_keep_alive: DateTime<Utc>,
    pub(crate) tc2_agent_state: Tc2AgentState,
    pub(crate) rtc_alarm_state: RtcAlarm,
    pub(crate) ecc_error_addresses: Vec<(BlockIndex, PageIndex)>,
    pub(crate) flash_backing_storage: Vec<StorageBlock>,
    pub(crate) pending_forced_offload_request: bool,
    pub(crate) prefer_not_to_offload_files_now: bool,
    pub(crate) file_download: Option<Vec<u8>>,
    pub(crate) file_part_count: usize,
    pub(crate) file_download_start: Instant,
    pub(crate) medium_power_recording_start: DateTime<Utc>,
    pub(crate) fake_pi_recording_state: RecordingState,
    pub(crate) rosc_drive_iterator: usize,
    pub(crate) files_offloaded: Vec<FileOffload>,
    pub(crate) events_offloaded: Vec<EventOffload>,
    // The number of files the rp2040 reported in each startup handshake, in order.
    pub(crate) handshake_file_counts: Vec<u16>,
    // Recording start timestamps of files the fake pi got in full from medium power streaming.
    pub(crate) medium_power_offloaded_timestamps: Vec<u64>,
    // When set, every nth lepton frame is sent with a misaligned telemetry header and garbage
    // pixels, which the firmware should skip.
    pub(crate) invalid_frame_every: Option<u32>,
    // Offloaded CPTV files whose decoded pixels were checked against the header min and max,
    // and a description of each one where they didn't match.
    pub(crate) cptv_files_pixel_checked: usize,
    pub(crate) cptv_pixel_range_mismatches: Vec<String>,
    pub(crate) device_config: Option<DeviceConfig>,
    pub(crate) firmware_device_config: Option<FirmwareDeviceConfig>,
    pub(crate) thermal_trigger_offsets_mins: Option<Vec<u32>>,
    // Keep looping the first n frames of the CPTV clip(s) for the whole of each trigger minute,
    // so that consecutive trigger minutes give continuous motion (choose n so that the subject
    // doesn't leave the frame).
    pub(crate) loop_first_n_cptv_frames_during_thermal_triggers: Option<u32>,
    pub(crate) frames_into_current_cptv_clip: u32,
    pub(crate) cptv_files: Option<Vec<String>>,
    pub(crate) current_cptv_file: Option<String>,
    pub(crate) cptv_decoder: Option<codec::decode::CptvDecoder<std::fs::File>>,
    pub(crate) current_thermal_window: Option<(DateTime<Utc>, DateTime<Utc>)>,
    pub(crate) current_test_window: (DateTime<Utc>, DateTime<Utc>),
    pub(crate) next_rpi_response: [u8; RPI_RETURN_PAYLOAD_LENGTH],
    pub(crate) restart_num: u32,
    pub(crate) offloads_fail_on_restart_iteration: Option<u32>,
    // Once this many files have been offloaded in total, the rPi stops responding for the rest
    // of that restart iteration (only once), so an offload fails part way through.
    pub(crate) offloads_fail_after_n_files: Option<usize>,
    pub(crate) offloads_failed_after_n_files_on_restart_iteration: Option<u32>,
    pub(crate) audio_recording_fails_on_restart_iteration: Option<u32>,
    pub(crate) dma_read_address: u32,
}

impl SimState {
    /// Resets the parts of the RP2040's simulated peripheral state that a restart of
    /// the RP2040 would clear.
    pub fn reset_rp2040(&mut self) {
        self.rosc_drive_iterator = 0;
    }

    pub fn update_camera_state(&mut self) {
        if self.camera_state == CameraState::PoweringOn
            && self.current_time
                >= self.powering_on_time + chrono::Duration::seconds(POWER_ON_TIME_SECONDS as i64)
        {
            self.camera_state = CameraState::PoweredOn;
        } else if self.camera_state == CameraState::PoweringOff
            && self.current_time
                >= self.powering_on_time + chrono::Duration::seconds(POWER_OFF_TIME_SECONDS as i64)
        {
            self.camera_state = CameraState::PoweredOff;
            self.tc2_agent_state.unset_flag(tc2_agent_state::READY);
            self.last_frame = None;
            self.frame_num = 0;
        }
    }
}

pub struct FileOffload {
    pub size: usize,
    pub file_type: FileType,
    pub recording_time: DateTime<Utc>,
    pub offloaded_at: DateTime<Utc>,
}

impl core::fmt::Debug for FileOffload {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> Result<(), std::fmt::Error> {
        write!(
            f,
            "{}",
            format!(
                r#"FileOffload {{
    size: {},
    file_type: {:?},
    recording_time: {},
    offloaded_at: {}
}}"#,
                self.size,
                self.file_type,
                FormattedNZTime(self.recording_time),
                FormattedNZTime(self.offloaded_at)
            )
        )
    }
}

pub struct EventOffload {
    pub(crate) event: LoggerEvent,
    pub(crate) offloaded_at: DateTime<Utc>,
}

impl core::fmt::Debug for EventOffload {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(
            f,
            "{}",
            format!(
                r#"EventOffload {{
    event: LoggerEvent {{
        event: {:?} {},
        time: {}
    }},
    offloaded_at: {},
}}"#,
                self.event.event,
                self.event.inner_time(),
                FormattedNZTime(
                    DateTime::from_timestamp_millis(self.event.timestamp / 1000)
                        .unwrap_or(chrono::Local::now().with_timezone(&Utc))
                ),
                FormattedNZTime(self.offloaded_at)
            )
        )
    }
}

thread_local! {
    pub static TEST_SIM_STATE: RefCell<SimState> = RefCell::new(SimState {
        used: false,
        powering_on_time: Default::default(),
        current_time: Default::default(),
        last_frame: None,
        frame_num: 0,
        expected_attiny_firmware_version: 1,
        camera_state: CameraState::PoweringOn,
        attiny_power_ctrl_state: 0,
        attiny_keep_alive: Utc::now(),
        tc2_agent_state: Default::default(),
        rtc_alarm_state: RtcAlarm {
            minutes: 0,
            hours: 0,
            day: 0,
            weekday_alarm_mode: 0,
            enabled: 0
        },
        ecc_error_addresses: vec![],
        flash_backing_storage: vec![
            StorageBlock {
                inner: [StoragePage {
                    inner: [0xff; 2048 + 128]
                }; 64]
            };
            2048
        ],
        pending_forced_offload_request: false,
        prefer_not_to_offload_files_now: false,
        file_download: None,
        file_part_count: 0,
        file_download_start: Instant::now(),
        medium_power_recording_start: Default::default(),
        fake_pi_recording_state: RecordingState::new(),
        rosc_drive_iterator: 0,
        files_offloaded: vec![],
        events_offloaded: vec![],
        handshake_file_counts: vec![],
        medium_power_offloaded_timestamps: vec![],
        invalid_frame_every: None,
        cptv_files_pixel_checked: 0,
        cptv_pixel_range_mismatches: vec![],
        device_config: None,
        firmware_device_config: None,
        thermal_trigger_offsets_mins: None,
        loop_first_n_cptv_frames_during_thermal_triggers: None,
        frames_into_current_cptv_clip: 0,
        current_test_window: (Utc::now(), Utc::now()),
        current_thermal_window: Some((Utc::now(), Utc::now())),
        cptv_files: None,
        current_cptv_file: None,
        cptv_decoder: None,
        next_rpi_response: [0; RPI_RETURN_PAYLOAD_LENGTH],
        restart_num: 0,
        offloads_fail_on_restart_iteration: None,
        offloads_fail_after_n_files: None,
        offloads_failed_after_n_files_on_restart_iteration: None,
        audio_recording_fails_on_restart_iteration: None,
        dma_read_address: 0,
    });

}
