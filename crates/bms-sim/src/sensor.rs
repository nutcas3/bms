use bms_hal::{
    ContactorBank, ContactorCommand, ContactorFeedback, CurrentSensorBlocking, MilliAmps,
};

#[derive(Copy, Clone, Debug, Default)]
pub struct SimulatedCurrentSensor {
    pub current: MilliAmps,
    pub zero_offset: MilliAmps,
}

impl CurrentSensorBlocking for SimulatedCurrentSensor {
    type Error = core::convert::Infallible;

    fn read_current(&mut self) -> Result<MilliAmps, Self::Error> {
        Ok(MilliAmps(self.current.raw() + self.zero_offset.raw()))
    }

    fn calibrate_zero_offset(&mut self) -> Result<(), Self::Error> {
        self.zero_offset = MilliAmps::ZERO;
        Ok(())
    }
}

#[derive(Copy, Clone, Debug, Default)]
pub struct SimulatedContactorBank {
    command: ContactorCommand,
}

impl ContactorBank for SimulatedContactorBank {
    type Error = core::convert::Infallible;

    fn apply_command(&mut self, command: ContactorCommand) -> Result<(), Self::Error> {
        self.command = command;
        Ok(())
    }

    fn read_feedback(&mut self) -> Result<ContactorFeedback, Self::Error> {
        Ok(ContactorFeedback {
            negative_closed: self.command.negative_closed,
            precharge_closed: self.command.precharge_closed,
            main_positive_closed: self.command.main_positive_closed,
            auxiliary_feedback_valid: true,
        })
    }
}
