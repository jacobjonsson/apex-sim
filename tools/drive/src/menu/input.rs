use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Input {
    Up,
    Down,
    Left,
    Right,
    Select,
    Back,
    PageUp,
    PageDown,
    Home,
    End,
}

impl Input {
    pub const ALL: [Input; 10] = [
        Input::Up,
        Input::Down,
        Input::Left,
        Input::Right,
        Input::Select,
        Input::Back,
        Input::PageUp,
        Input::PageDown,
        Input::Home,
        Input::End,
    ];

    fn repeats(self) -> bool {
        matches!(self, Input::Up | Input::Down | Input::Left | Input::Right | Input::PageUp | Input::PageDown)
    }
}

pub mod vk {
    pub const BACKSPACE: u32 = 0x08;
    pub const ENTER: u32 = 0x0D;
    pub const ESCAPE: u32 = 0x1B;
    pub const SPACE: u32 = 0x20;
    pub const PAGE_UP: u32 = 0x21;
    pub const PAGE_DOWN: u32 = 0x22;
    pub const END: u32 = 0x23;
    pub const HOME: u32 = 0x24;
    pub const LEFT: u32 = 0x25;
    pub const UP: u32 = 0x26;
    pub const RIGHT: u32 = 0x27;
    pub const DOWN: u32 = 0x28;
}

pub fn from_key(key: u32) -> Option<Input> {
    Some(match key {
        vk::UP => Input::Up,
        vk::DOWN => Input::Down,
        vk::LEFT => Input::Left,
        vk::RIGHT => Input::Right,
        vk::ENTER | vk::SPACE => Input::Select,
        vk::ESCAPE | vk::BACKSPACE => Input::Back,
        vk::PAGE_UP => Input::PageUp,
        vk::PAGE_DOWN => Input::PageDown,
        vk::HOME => Input::Home,
        vk::END => Input::End,
        _ => return None,
    })
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct MenuButtons {
    pub up: Option<u32>,
    pub down: Option<u32>,
    pub left: Option<u32>,
    pub right: Option<u32>,
    pub select: Option<u32>,
    pub back: Option<u32>,
    pub page_up: Option<u32>,
    pub page_down: Option<u32>,
}

impl MenuButtons {
    pub fn or_paddles(self, upshift: Option<u32>, downshift: Option<u32>) -> Self {
        Self { left: self.left.or(downshift), right: self.right.or(upshift), ..self }
    }

    fn button(&self, input: Input) -> Option<u32> {
        match input {
            Input::Up => self.up,
            Input::Down => self.down,
            Input::Left => self.left,
            Input::Right => self.right,
            Input::Select => self.select,
            Input::Back => self.back,
            Input::PageUp => self.page_up,
            Input::PageDown => self.page_down,
            Input::Home | Input::End => None,
        }
    }
}

pub fn hat_direction(pov: Option<u32>) -> Option<Input> {
    let v = pov?;
    if v & 0xFFFF == 0xFFFF || v >= 36_000 {
        return None;
    }
    Some(match v {
        0..=4_500 | 31_500..=35_999 => Input::Up,
        4_501..=13_499 => Input::Right,
        13_500..=22_500 => Input::Down,
        _ => Input::Left,
    })
}

const REPEAT_DELAY: f64 = 0.45;
const REPEAT_EVERY: f64 = 0.11;

#[derive(Debug, Clone)]
pub struct WheelNav {
    buttons: MenuButtons,
    held: [Option<f64>; Input::ALL.len()],
}

impl WheelNav {
    pub fn new(buttons: MenuButtons) -> Self {
        Self { buttons, held: [None; Input::ALL.len()] }
    }

    pub fn set_buttons(&mut self, buttons: MenuButtons, mask: u128, pov: Option<u32>, time: f64) {
        if buttons != self.buttons {
            self.buttons = buttons;
            self.update(mask, pov, time);
        }
    }

    pub fn update(&mut self, mask: u128, pov: Option<u32>, time: f64) -> Vec<Input> {
        let hat = hat_direction(pov);
        let mut out = Vec::new();
        for (i, input) in Input::ALL.into_iter().enumerate() {
            let button = self.buttons.button(input).is_some_and(|b| b < 128 && mask >> b & 1 == 1);
            let down = button || hat == Some(input);
            match (down, self.held[i]) {
                (false, _) => self.held[i] = None,
                (true, None) => {
                    self.held[i] = Some(time + REPEAT_DELAY - REPEAT_EVERY);
                    out.push(input);
                }
                (true, Some(since)) if input.repeats() && time - since >= REPEAT_EVERY => {
                    self.held[i] = Some(since + REPEAT_EVERY);
                    out.push(input);
                }
                (true, Some(_)) => {}
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keys_map_to_inputs() {
        assert_eq!(from_key(vk::UP), Some(Input::Up));
        assert_eq!(from_key(vk::ENTER), Some(Input::Select));
        assert_eq!(from_key(vk::ESCAPE), Some(Input::Back));
        assert_eq!(from_key(vk::PAGE_DOWN), Some(Input::PageDown));
        assert_eq!(from_key(vk::HOME), Some(Input::Home));
        assert_eq!(from_key(0x43), None);
    }

    #[test]
    fn the_hat_points_the_nearest_way() {
        assert_eq!(hat_direction(None), None);
        assert_eq!(hat_direction(Some(0xFFFF_FFFF)), None);
        assert_eq!(hat_direction(Some(0)), Some(Input::Up));
        assert_eq!(hat_direction(Some(9_000)), Some(Input::Right));
        assert_eq!(hat_direction(Some(18_000)), Some(Input::Down));
        assert_eq!(hat_direction(Some(27_000)), Some(Input::Left));
        assert_eq!(hat_direction(Some(4_500)), Some(Input::Up));
        assert_eq!(hat_direction(Some(13_500)), Some(Input::Down));
    }

    #[test]
    fn wheel_presses_give_inputs_once_and_held_directions_repeat() {
        let buttons = MenuButtons { select: Some(3), back: Some(7), ..MenuButtons::default() }.or_paddles(Some(12), Some(13));
        assert_eq!((buttons.left, buttons.right), (Some(13), Some(12)));
        let mut nav = WheelNav::new(buttons);
        let mut t = 0.0;
        let mut poll = |nav: &mut WheelNav, mask: u128, pov: Option<u32>, seconds: f64| {
            let mut got = Vec::new();
            let end = t + seconds;
            while t < end - 1e-9 {
                got.extend(nav.update(mask, pov, t));
                t += 0.01;
            }
            got
        };
        assert!(poll(&mut nav, 0, None, 0.1).is_empty());
        assert_eq!(poll(&mut nav, 1 << 3, None, 1.0), [Input::Select]);
        assert!(poll(&mut nav, 0, None, 0.05).is_empty());
        let mut got = poll(&mut nav, 1 << 12, None, 0.05);
        got.extend(poll(&mut nav, 0, None, 0.05));
        got.extend(poll(&mut nav, 1 << 12, None, 0.05));
        assert_eq!(got, [Input::Right, Input::Right]);
        poll(&mut nav, 0, None, 0.05);
        let held = poll(&mut nav, 0, Some(18_000), 1.0);
        assert!(held.iter().all(|i| *i == Input::Down));
        assert_eq!(held.len(), 6, "{held:?}");
        assert_eq!(poll(&mut nav, 1 << 7 | 1 << 40, Some(0xFFFF), 0.05), [Input::Back]);
        let mut paged = WheelNav::new(MenuButtons { page_down: Some(5), ..MenuButtons::default() });
        assert_eq!(paged.update(1 << 5, None, 0.0), [Input::PageDown]);
        assert!(paged.update(1 << 5, None, 0.2).is_empty());
        assert_eq!(paged.update(1 << 5, None, 0.5), [Input::PageDown]);
        let mut bare = WheelNav::new(MenuButtons::default());
        assert_eq!(bare.update(u128::MAX, Some(27_000), 0.0), [Input::Left]);
        let mut nav = WheelNav::new(MenuButtons::default());
        assert!(nav.update(1 << 9, None, 0.0).is_empty());
        nav.set_buttons(MenuButtons { select: Some(9), ..MenuButtons::default() }, 1 << 9, None, 0.01);
        assert!(nav.update(1 << 9, None, 0.02).is_empty());
        nav.update(0, None, 0.03);
        assert_eq!(nav.update(1 << 9, None, 0.04), [Input::Select]);
    }
}
