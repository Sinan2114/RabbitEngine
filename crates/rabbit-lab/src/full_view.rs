use crate::full::{equipment_name, motion_name, FullLab, FullParams};
use rabbit_body::{BodyEquipment as Equipment, BodyMotion as Motion};
use rabbit_render::{Presenter, RenderResult};
use serde_json::{json, Value};
use std::{sync::Arc, time::Instant};
use winit::{
    application::ApplicationHandler,
    dpi::PhysicalSize,
    event::{ElementState, MouseScrollDelta, WindowEvent},
    event_loop::{ActiveEventLoop, ControlFlow, EventLoop},
    keyboard::{KeyCode, PhysicalKey},
    window::{Window, WindowId},
};

struct View {
    lab: FullLab,
    win: Option<Arc<Window>>,
    swap: Option<Presenter>,
    last: Instant,
    carry: f64,
    yaw: f32,
    zoom: f32,
    frames: u32,
    limit: Option<u32>,
    hidden: bool,
    failure: Option<String>,
    interval_start: Instant,
    start: Option<Instant>,
    samples: Vec<f64>,
    recent: u32,
}
impl View {
    fn draw_frame(&mut self, ev: &ActiveEventLoop) -> RenderResult<()> {
        if self.limit.is_some_and(|n| self.frames >= n) {
            ev.exit();
            return Ok(());
        }
        let Some(swap) = &mut self.swap else {
            return Ok(());
        };
        let now = Instant::now();
        let dt = (now - self.last).as_secs_f64();
        self.last = now;
        self.carry = (self.carry + dt.min(0.1)).min(8. / 120.);
        while self.carry >= 1. / 120. {
            self.lab.tick()?;
            self.carry -= 1. / 120.;
        }
        self.lab.update_visual()?;
        self.lab.draw(self.yaw, self.zoom)?;
        if swap.present(&self.lab.renderer)? {
            let done = Instant::now();
            if self.start.is_some() && self.limit.is_some() {
                self.samples.push(dt * 1000.);
            }
            self.start.get_or_insert(done);
            self.frames += 1;
            self.recent += 1;
            let elapsed = (done - self.interval_start).as_secs_f64();
            if elapsed >= 1. {
                let m = self.lab.rig.body_metrics();
                if let Some(w) = &self.win {
                    w.set_title(&format!("RabbitEngine | Human | {:.1} FPS | {} / {} + {:.1} kg | displacement {:.2} mm | M: motion, A: equip, D: diagnostic, arrows: orbit, wheel: zoom",self.recent as f64/elapsed,motion_name(self.lab.p.motion),equipment_name(self.lab.p.equipment),m.equipment_mass_kg,m.max_tissue_displacement_m*1000.));
                }
                self.recent = 0;
                self.interval_start = done;
            }
            if self.limit.is_some_and(|n| self.frames >= n) {
                ev.exit();
            }
        } else if self.hidden && self.limit.is_some() {
            return Err("hidden surface could not present".into());
        }
        Ok(())
    }
    fn draw_or_stop(&mut self, ev: &ActiveEventLoop) {
        if let Err(e) = self.draw_frame(ev) {
            self.failure = Some(e.to_string());
            ev.exit();
        }
    }
}
impl ApplicationHandler for View {
    fn resumed(&mut self, ev: &ActiveEventLoop) {
        if self.win.is_some() {
            return;
        }
        let attrs = Window::default_attributes()
            .with_title("RabbitEngine | Human lab | M motion / A armour")
            .with_visible(!self.hidden)
            .with_inner_size(PhysicalSize::new(self.lab.p.width, self.lab.p.height));
        let init = (|| -> RenderResult<_> {
            let w = Arc::new(ev.create_window(attrs)?);
            let sz = w.inner_size();
            let s = self
                .lab
                .renderer
                .presenter(w.clone(), sz.width, sz.height)?;
            Ok((w, s))
        })();
        match init {
            Ok((w, s)) => {
                self.win = Some(w);
                self.swap = Some(s);
                self.last = Instant::now();
                self.interval_start = self.last;
            }
            Err(e) => {
                self.failure = Some(e.to_string());
                ev.exit();
            }
        }
    }
    fn window_event(&mut self, ev: &ActiveEventLoop, _: WindowId, event: WindowEvent) {
        match event {
            WindowEvent::CloseRequested => ev.exit(),
            WindowEvent::Resized(sz) => {
                if let Some(s) = &mut self.swap {
                    s.resize(&self.lab.renderer, sz.width, sz.height)
                }
            }
            WindowEvent::RedrawRequested if !self.hidden => self.draw_or_stop(ev),
            WindowEvent::MouseWheel { delta, .. } => {
                let y = match delta {
                    MouseScrollDelta::LineDelta(_, y) => y,
                    MouseScrollDelta::PixelDelta(p) => (p.y / 70.) as f32,
                };
                self.zoom = (self.zoom * (y * 0.10).exp()).clamp(0.4, 4.0);
            }
            WindowEvent::KeyboardInput { event, .. }
                if event.state == ElementState::Pressed && !event.repeat =>
            {
                if let PhysicalKey::Code(k) = event.physical_key {
                    match k {
                        KeyCode::Escape => ev.exit(),
                        KeyCode::KeyM => {
                            self.lab.p.motion = match self.lab.p.motion {
                                Motion::Stand => Motion::Walk,
                                Motion::Walk => Motion::Jump,
                                Motion::Jump | Motion::BarbellSquat => Motion::Stand,
                            }
                        }
                        KeyCode::KeyA => {
                            let next = match self.lab.p.equipment {
                                Equipment::Baseline => Equipment::Cloth,
                                Equipment::Cloth | Equipment::Armor => Equipment::Baseline,
                            };
                            if let Err(e) = self.lab.set_equipment(next) {
                                self.failure = Some(e.to_string());
                                ev.exit();
                            }
                        }
                        KeyCode::KeyD => {
                            if let Err(e) = self.lab.toggle_diagnostic() {
                                self.failure = Some(e.to_string());
                                ev.exit();
                            }
                        }
                        KeyCode::Space => {
                            self.lab.p.motion = if self.lab.p.motion == Motion::Stand {
                                Motion::Walk
                            } else {
                                Motion::Stand
                            }
                        }
                        KeyCode::ArrowLeft => self.yaw -= 0.12,
                        KeyCode::ArrowRight => self.yaw += 0.12,
                        _ => {}
                    }
                }
            }
            _ => {}
        }
    }
    fn about_to_wait(&mut self, ev: &ActiveEventLoop) {
        if self.hidden {
            self.draw_or_stop(ev)
        } else if let Some(w) = &self.win {
            w.request_redraw();
        }
    }
}
pub fn run(p: FullParams, max: Option<u32>, hidden: bool) -> RenderResult<Value> {
    if hidden && max.is_none() {
        return Err("hidden viewer needs --frames (bounded smoke only)".into());
    }
    let event_loop = EventLoop::new()?;
    event_loop.set_control_flow(ControlFlow::Poll);
    let mut v = View {
        lab: FullLab::new(p.clone())?,
        win: None,
        swap: None,
        last: Instant::now(),
        carry: 0.,
        yaw: 0.35,
        zoom: 1.,
        frames: 0,
        limit: max,
        hidden,
        failure: None,
        interval_start: Instant::now(),
        start: None,
        samples: Vec::new(),
        recent: 0,
    };
    event_loop.run_app(&mut v)?;
    v.lab.renderer.wait();
    if let Some(e) = v.failure {
        return Err(e.into());
    }
    let secs = v.start.map(|s| s.elapsed().as_secs_f64()).unwrap_or(0.);
    let interval = crate::lab::summary(v.samples);
    Ok(
        json!({"mode":if hidden{"full_body_hidden_window_present_smoke"}else{"full_body_interactive_window"},"adapter":v.lab.adapter(),"params":p.json(),"presented_frames":v.frames,
        "present_rate_fps":if secs>0.{Some(v.frames.saturating_sub(1) as f64/secs)}else{None},"frame_interval_ms":interval,"present_mode":"FIFO","scanout_verified":false,"state":v.lab.info()}),
    )
}
