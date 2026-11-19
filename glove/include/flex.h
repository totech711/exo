#ifndef FLEX_H
#define FLEX_H

#define FINGERSNUM 5

// Triggers an ADC scan and fills finger_degrees[FINGERSNUM] with each finger's angle
int readflexsensors(float *finger_degrees);

#endif
