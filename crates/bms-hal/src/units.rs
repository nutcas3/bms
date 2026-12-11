use core::ops::{Add, Sub};

macro_rules! unit {
    ($name:ident, $repr:ty) => {
        #[derive(Copy, Clone, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
        pub struct $name(pub $repr);

        impl $name {
            pub const ZERO: Self = Self(0);
            pub const fn new(value: $repr) -> Self {
                Self(value)
            }
            pub const fn raw(self) -> $repr {
                self.0
            }
        }

        impl Add for $name {
            type Output = Self;
            fn add(self, rhs: Self) -> Self::Output {
                Self(self.0 + rhs.0)
            }
        }

        impl Sub for $name {
            type Output = Self;
            fn sub(self, rhs: Self) -> Self::Output {
                Self(self.0 - rhs.0)
            }
        }
    };
}

unit!(MilliVolts, i32);
unit!(MilliAmps, i32);
unit!(MilliOhms, i32);
unit!(DeciCelsius, i16);
unit!(PercentMilli, i32);
unit!(Milliseconds, u64);
unit!(MilliAmpHours, i64);

impl MilliVolts {
    pub fn as_volts(self) -> f32 {
        self.0 as f32 / 1000.0
    }
}

impl MilliAmps {
    pub fn as_amps(self) -> f32 {
        self.0 as f32 / 1000.0
    }
}

impl DeciCelsius {
    pub fn as_celsius(self) -> f32 {
        self.0 as f32 / 10.0
    }
}

impl PercentMilli {
    pub const FULL: Self = Self(100_000);
    pub const fn clamped(value: i32) -> Self {
        if value < 0 {
            Self(0)
        } else if value > 100_000 {
            Self(100_000)
        } else {
            Self(value)
        }
    }
    pub fn as_percent(self) -> f32 {
        self.0 as f32 / 1000.0
    }
}
