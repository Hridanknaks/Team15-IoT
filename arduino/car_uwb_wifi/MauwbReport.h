#pragma once

#include <math.h>
#include <stdio.h>
#include <string.h>

struct UwbRangeReport {
  int tagId, sequence;
  unsigned int mask;
  long centimeters[8];
  long anchorIds[8];
};

// Legacy: range:(...),rssi:(...)
// v1.1.3: range:(...),rssi:(...),ancid:(...)
// v1.1.6: range:(...),ancid:(...)
// Each validity bit selects a SLOT; ancid maps that slot to a physical anchor.
inline bool parseMauwbReport(const char *line, UwbRangeReport &report) {
  int consumed = 0;
  int count = sscanf(line,
      "AT+RANGE=tid:%d,mask:%x,seq:%d,range:(%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld)%n",
      &report.tagId, &report.mask, &report.sequence,
      &report.centimeters[0], &report.centimeters[1], &report.centimeters[2], &report.centimeters[3],
      &report.centimeters[4], &report.centimeters[5], &report.centimeters[6], &report.centimeters[7],
      &consumed);
  if (count != 11 || consumed == 0 || report.tagId < 0 || report.tagId > 63 ||
      report.mask > 255 || report.sequence < 0 || report.sequence > 255) return false;
  for (int i = 0; i < 8; ++i) report.anchorIds[i] = i;
  bool hasRssi = false, hasIds = false;
  const char *tail = line + consumed;
  while (*tail) {
    consumed = 0;
    if (strncmp(tail, ",rssi:", 6) == 0 && !hasRssi) {
      double rssi[8];
      count = sscanf(tail, ",rssi:(%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf)%n",
          &rssi[0], &rssi[1], &rssi[2], &rssi[3], &rssi[4], &rssi[5], &rssi[6], &rssi[7],
          &consumed);
      if (count != 8 || consumed == 0) return false;
      for (int i = 0; i < 8; ++i) if (!isfinite(rssi[i])) return false;
      hasRssi = true;
    } else if (strncmp(tail, ",ancid:", 7) == 0 && !hasIds) {
      count = sscanf(tail, ",ancid:(%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld)%n",
          &report.anchorIds[0], &report.anchorIds[1], &report.anchorIds[2], &report.anchorIds[3],
          &report.anchorIds[4], &report.anchorIds[5], &report.anchorIds[6], &report.anchorIds[7],
          &consumed);
      if (count != 8 || consumed == 0) return false;
      hasIds = true;
    } else return false;
    tail += consumed;
  }
  if (!hasRssi && !hasIds) return false;
  for (int i = 0; i < 8; ++i) {
    if (!(report.mask & (1U << i))) continue;
    if (report.anchorIds[i] < 0 || report.anchorIds[i] > 2147483647L) return false;
    for (int j = 0; j < i; ++j) {
      if ((report.mask & (1U << j)) && report.anchorIds[j] == report.anchorIds[i]) return false;
    }
  }
  return true;
}
