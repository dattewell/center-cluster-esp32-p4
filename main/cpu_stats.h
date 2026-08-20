#pragma once

// Creates the top-mid per-core CPU load overlay (anchored below the DEMO
// badge) and starts its 1Hz update timer. Call once from app_main(), after
// demo_badge_init().
void cpu_stats_init(void);
