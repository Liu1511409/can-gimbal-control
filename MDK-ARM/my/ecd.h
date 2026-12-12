
#ifndef 	ECD_H
#define ECD_H

#include "struct_typedef.h"

float  angleToMotor(float theta) ;
fp32 getMinMotorSteps(fp32 currentMotor, fp32 targetMotor);

	float encoderToAngleInt(float enc);
#endif


