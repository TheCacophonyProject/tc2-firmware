//! An emulated Lepton camera that produces frames in real time: one every 115ms
//! (about 8.7 frames per second).
//!
//! By default it shows the same "held" frame over and over, so nothing moves and
//! nothing triggers a recording. The held frame is the first frame of a CPTV file,
//! or a flat frame if no file is given.
//!
//! Scenes are CPTV files that can be played on request (see control.rs). Playing a
//! scene happens in three stages:
//!
//! 1. Fade from the held frame to the scene's first frame.
//! 2. Play the scene's frames in order.
//! 3. Fade back to the held frame.
//!
//! Each fade changes no pixel by more than [`MAX_STEP`] per frame. That keeps the
//! fades from looking like motion to either the firmware (which counts a change of
//! more than 50 raw units on a few pixels as motion) or thermal-recorder; only the
//! scene itself should trigger anything.

extern crate std;
use crate::frame_processing::FrameBuffer;
use crate::tests::mocks::bsp::hal::sio::write_lepton_frame;
use codec::decode::{CptvDecoder, CptvFrame};
use log::info;
use std::collections::BTreeMap;
use std::format;
use std::path::Path;
use std::string::{String, ToString};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};
use std::vec::Vec;

/// Time between Lepton frames.
const FRAME_INTERVAL: Duration = Duration::from_millis(115);
/// Every pixel's raw value in the flat frame. A radiometric Lepton 3.5 reports
/// centikelvin, so this is 290.00K, about 17°C.
const FLAT_FRAME_VALUE: u16 = 29_000;
/// The most any pixel may change from one frame to the next while fading between the
/// held frame and a scene. 20 raw units is 0.2°C, well under the firmware's motion
/// threshold.
const MAX_STEP: u16 = 20;

/// A request from the control port. The Lepton picks it up when it makes its next
/// frame.
#[derive(Clone, Debug, PartialEq)]
pub enum Request {
    Play(String),
    Hold,
}

/// State shared between the Lepton and the control port.
#[derive(Default)]
pub struct Control {
    /// The latest request not yet picked up by the Lepton, if any.
    pub request: Option<Request>,
    /// The names of all scenes, so the control port can reject unknown ones.
    pub scenes: Vec<String>,
    /// What the Lepton is currently showing, for the control port's `status` reply.
    pub status: String,
}

pub type SharedControl = Arc<Mutex<Control>>;

enum Mode {
    /// Showing the held frame, or fading back to it after a scene.
    Hold,
    /// Fading to the scene's first frame. Once there, switches to `Playing`.
    Entering { scene: String },
    /// Playing the scene's frames; `next` is the index of the next frame to show.
    Playing { scene: String, next: usize },
}

pub struct Lepton {
    /// The frame shown when no scene is playing.
    held: CptvFrame,
    /// Each scene's frames, by scene name.
    scenes: BTreeMap<String, Vec<CptvFrame>>,
    /// The frame currently being shown. Only its pixels ever change: its other
    /// fields (temperatures, FFC times) always stay the held frame's.
    shown: CptvFrame,
    mode: Mode,
    control: SharedControl,
    frame_num: u32,
    next_frame: Instant,
}

impl Lepton {
    pub fn new(
        cptv: Option<&Path>,
        scenes_dir: Option<&Path>,
        control: SharedControl,
    ) -> Result<Lepton, String> {
        let held = match cptv {
            Some(path) => first_frame(path)?,
            None => flat_frame(),
        };
        let scenes = match scenes_dir {
            Some(dir) => load_scenes(dir)?,
            None => BTreeMap::new(),
        };
        {
            let mut control = control.lock().unwrap();
            control.scenes = scenes.keys().cloned().collect();
            control.status = "hold".to_string();
        }
        Ok(Lepton {
            shown: held.clone(),
            held,
            scenes,
            mode: Mode::Hold,
            control,
            frame_num: 0,
            next_frame: Instant::now(),
        })
    }

    pub fn wait_for_next_frame(&mut self) {
        let now = Instant::now();
        if self.next_frame > now {
            thread::sleep(self.next_frame - now);
            self.next_frame += FRAME_INTERVAL;
        } else {
            // The next frame is already overdue: the firmware fell behind, or wasn't
            // reading frames. A real Lepton doesn't wait for the firmware, so don't
            // try to catch up; just schedule the next frame from now.
            self.next_frame = now + FRAME_INTERVAL;
        }
    }

    pub fn copy_frame(&mut self, frame_buffer: &mut FrameBuffer) {
        self.step();
        write_lepton_frame(frame_buffer, &self.shown, self.frame_num, false);
        self.frame_num += 1;
    }

    /// Advances what's shown by one frame, first acting on any new request from the
    /// control port.
    fn step(&mut self) {
        let request = self.control.lock().unwrap().request.take();
        match request {
            Some(Request::Play(scene)) if self.scenes.contains_key(&scene) => {
                info!("Scene {scene}");
                self.mode = Mode::Entering { scene };
            }
            Some(Request::Play(scene)) => info!("No scene {scene}"),
            Some(Request::Hold) => {
                info!("Holding the frame");
                self.mode = Mode::Hold;
            }
            None => {}
        }
        match &mut self.mode {
            Mode::Hold => {
                let held = self.held.image_data.data();
                move_towards(&mut self.shown, held);
            }
            Mode::Entering { scene } => {
                let first = self.scenes[scene.as_str()][0].image_data.data();
                if move_towards(&mut self.shown, first) {
                    let scene = scene.clone();
                    self.mode = Mode::Playing { scene, next: 0 };
                }
            }
            Mode::Playing { scene, next } => {
                let frames = &self.scenes[scene.as_str()];
                // Show the scene's next frame as-is, with no limit on how much it
                // changes. Only the pixels are copied: the other fields stay the held
                // frame's, as the camera itself hasn't changed.
                self.shown.image_data = frames[*next].image_data.clone();
                *next += 1;
                if *next >= frames.len() {
                    info!("Scene {scene} done, returning to the held frame");
                    self.mode = Mode::Hold;
                }
            }
        }
        let status = match &self.mode {
            Mode::Hold => "hold".to_string(),
            Mode::Entering { scene } => format!("entering {scene}"),
            Mode::Playing { scene, .. } => format!("playing {scene}"),
        };
        self.control.lock().unwrap().status = status;
    }
}

/// One step of a fade: moves each pixel of `frame` towards `target` by at most
/// [`MAX_STEP`]. Returns true once `frame` matches `target` exactly.
fn move_towards(frame: &mut CptvFrame, target: &[u16]) -> bool {
    let mut arrived = true;
    for (px, &want) in frame.image_data.view_mut(0, 0, 160, 120).zip(target) {
        if *px != want {
            let step = (*px).abs_diff(want).min(MAX_STEP);
            *px = if *px < want { *px + step } else { *px - step };
            arrived &= *px == want;
        }
    }
    arrived
}

/// The first frame of the CPTV file at `path`, skipping any background frames.
fn first_frame(path: &Path) -> Result<CptvFrame, String> {
    let mut decoder = CptvDecoder::<std::fs::File>::from_path(path)
        .map_err(|e| format!("opening {}: {e:?}", path.display()))?;
    loop {
        let frame = decoder
            .next_frame()
            .map_err(|e| format!("reading a frame from {}: {e:?}", path.display()))?;
        if !frame.is_background_frame {
            return Ok(frame.clone());
        }
    }
}

/// Loads every `*.cptv` file in `dir` as a scene, named after the file without its
/// extension (so `cat.cptv` becomes the scene `cat`). Background frames are skipped.
fn load_scenes(dir: &Path) -> Result<BTreeMap<String, Vec<CptvFrame>>, String> {
    let mut scenes = BTreeMap::new();
    let entries = std::fs::read_dir(dir).map_err(|e| format!("reading {}: {e}", dir.display()))?;
    for entry in entries {
        let path = entry.map_err(|e| e.to_string())?.path();
        if path.extension().is_none_or(|ext| ext != "cptv") {
            continue;
        }
        let name = path.file_stem().unwrap().to_string_lossy().into_owned();
        let mut decoder = CptvDecoder::<std::fs::File>::from_path(&path)
            .map_err(|e| format!("opening {}: {e:?}", path.display()))?;
        let mut frames = Vec::new();
        while let Ok(frame) = decoder.next_frame() {
            if !frame.is_background_frame {
                frames.push(frame.clone());
            }
        }
        if frames.is_empty() {
            return Err(format!("{} has no frames", path.display()));
        }
        info!("Scene {name}: {} frames", frames.len());
        scenes.insert(name, frames);
    }
    Ok(scenes)
}

fn flat_frame() -> CptvFrame {
    let mut frame = CptvFrame::new();
    for px in frame.image_data.view_mut(0, 0, 160, 120) {
        *px = FLAT_FRAME_VALUE;
    }
    frame.frame_temp_c = 25.0;
    frame.last_ffc_temp_c = 25.0;
    frame
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame_of(value: u16) -> CptvFrame {
        let mut frame = flat_frame();
        for px in frame.image_data.view_mut(0, 0, 160, 120) {
            *px = value;
        }
        frame
    }

    fn lepton(held: u16, scene: &[u16]) -> Lepton {
        let control = SharedControl::default();
        let mut lepton = Lepton {
            held: frame_of(held),
            scenes: BTreeMap::from([(
                "scene".to_string(),
                scene.iter().map(|v| frame_of(*v)).collect(),
            )]),
            shown: frame_of(held),
            mode: Mode::Hold,
            control: control.clone(),
            frame_num: 0,
            next_frame: Instant::now(),
        };
        control.lock().unwrap().scenes = std::vec!["scene".to_string()];
        lepton.shown = frame_of(held);
        lepton
    }

    fn pixel(lepton: &Lepton) -> u16 {
        lepton.shown.image_data.data()[0]
    }

    #[test]
    fn holds_the_frame_until_asked() {
        let mut lepton = lepton(29_000, &[30_000]);
        for _ in 0..10 {
            lepton.step();
            assert_eq!(pixel(&lepton), 29_000);
        }
        assert_eq!(lepton.control.lock().unwrap().status, "hold");
    }

    #[test]
    fn plays_a_scene_without_a_jump_into_or_out_of_it() {
        // The scene starts 1000 raw units (10°C) away from the held frame, so a jump
        // straight into it would look like motion.
        let mut lepton = lepton(29_000, &[30_000, 30_500, 30_000]);
        lepton.control.lock().unwrap().request = Some(Request::Play("scene".into()));
        let mut previous = pixel(&lepton);
        let mut shown = Vec::new();
        for _ in 0..400 {
            // While the scene plays, its frames are shown exactly as recorded. During
            // the fades in and out, no frame may differ from the last by more than
            // MAX_STEP.
            let playing = matches!(lepton.mode, Mode::Playing { .. });
            lepton.step();
            let now = pixel(&lepton);
            if playing {
                shown.push(now);
            } else {
                assert!(now.abs_diff(previous) <= MAX_STEP, "{previous} -> {now}");
            }
            previous = now;
        }
        assert_eq!(shown, [30_000, 30_500, 30_000]);
        assert_eq!(pixel(&lepton), 29_000, "back to the held frame");
    }

    #[test]
    fn unknown_scenes_are_ignored() {
        let mut lepton = lepton(29_000, &[30_000]);
        lepton.control.lock().unwrap().request = Some(Request::Play("nothing".into()));
        lepton.step();
        assert!(matches!(lepton.mode, Mode::Hold));
    }

    #[test]
    fn hold_ends_a_scene() {
        let mut lepton = lepton(29_000, &[30_000; 50]);
        lepton.control.lock().unwrap().request = Some(Request::Play("scene".into()));
        for _ in 0..80 {
            lepton.step();
        }
        assert!(matches!(lepton.mode, Mode::Playing { .. }));
        lepton.control.lock().unwrap().request = Some(Request::Hold);
        lepton.step();
        assert!(matches!(lepton.mode, Mode::Hold));
    }
}
