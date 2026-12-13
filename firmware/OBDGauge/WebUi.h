/*
 * WebUi.h — settings + live data + DTC + raw ELM terminal over HTTP
 * ---------------------------------------------------------------------------
 * Reachable at http://192.168.71.1 on the gauge's own hotspot, or at the
 * gauge's address on the adapter's Wi-Fi (shown in Settings > Info).
 * ---------------------------------------------------------------------------
 */
#pragma once
void webBegin();
void webLoop();
