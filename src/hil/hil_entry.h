#pragma once
// Called only from the HIL session task, after the scheduler starts.
void initializeHilSession();
bool pollHilSession(); // true while a session needs continuous service
