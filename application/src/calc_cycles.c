#include "calc_cycles.h"

int calc_cycles(int16_t *buffer, int buffer_size){
  // Algorithm approach: Count zero-crossings
  // A cycle = 2 zero crossings (positive --> negative, negative --> positive)
  // Detect sign changes in the data
  // Count transitions and divide by 2
}