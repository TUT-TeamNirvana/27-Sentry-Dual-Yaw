#include "shoot_test.h"

#if SHOOT_FORCE_FRIC_TEST
#include "shoot_fric_trigger.h"

void ShootTestApplyFrictionMode(void)
{
    ShootEnable(true);
    ShootArm(true);
    ShootRequestContinuous(true);
}
#endif
