#include "calc_cycles.h"
#include <zephyr/logging/log.h>

LOG_MODULE_DECLARE(main, LOG_LEVEL_DBG);

int calc_cycles(int16_t *buffer, int buffer_size){
  // Algorithm approach: Count zero-crossings
  // A cycle = 2 zero crossings (positive --> negative, negative --> positive)
  // Detect sign changes in the data
  // Count transitions and divide by 2

  if (buffer_size < 3) {
    return 0;
  }

  int32_t sum = 0;
  for (int i = 0; i < buffer_size; i++) {
    sum += buffer[i];
  }
  int16_t midpoint = sum / buffer_size;
  
  int cycles = 0;
  for (int i = 1; i < buffer_size; i++) {
    if (buffer[i-1] < midpoint && buffer[i] >= midpoint) {
      cycles++;
    }
  }
  
  LOG_INF("Midpoint: %d, Cycles: %d", midpoint, cycles);
  return cycles;
}
