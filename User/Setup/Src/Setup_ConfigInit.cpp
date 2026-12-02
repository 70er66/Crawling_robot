#include "Setup_ConfigInit.h"

void ALL_Setup_ConfigInit(void)
{
	TimeStamp::getInstance().init(&htim4);
	
}