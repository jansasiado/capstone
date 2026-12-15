#ifndef DOZE_H
#define DOZE_H
// Run the doze CNN on the current face crop (call right after face_detection() found a face).
// Returns 1 = asleep, 0 = awake. *asleep_permille = asleep probability x 1000.
int doze_classify(int *asleep_permille);
#endif
