#pragma once

// Spoken warnings through the Waveshare module's own speaker output (ES8311
// codec + amplifier, all on the module - nothing on the DashRPM carrier board
// is involved).

// Starts the speaker and the background task that plays the clips. Safe to
// call even if the audio hardware is missing: it logs the failure and the
// alerts then do nothing.
void voice_alert_init(void);

// Call with every fresh coolant reading. Says "Check engine temperature" when
// the coolant rises above COOLANT_ALERT_ON_C, and repeats it while it stays hot.
void voice_alert_coolant_update(float coolant_c);
