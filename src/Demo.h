#pragma once
// "Show off" mode: a fast tour of the best patterns, each with a random
// digit theme and a crossfade, for demonstrating the clock. Started from
// the dashboard; returns to normal (and the saved theme) when it's done.

void demoStart();
void demoStop();
bool demoActive();

// Call every loop(), before handling pattern requests.
void demoTick();
