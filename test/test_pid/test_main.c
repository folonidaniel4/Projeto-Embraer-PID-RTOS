#include <unity.h>
#include "pid.h"

void setUp(void){}
void tearDown(void){}

void test_proporcional(void){
    Pid p; pid_init(&p, 2.0f, 0.0f, 0.0f, 0.01f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 2.0f, pid_update(&p, 1.0f));
}

void test_saturacao(void) {
  Pid p; pid_init(&p, 100.0f, 0.0f, 0.0f, 0.01f);
  pid_set_limits(&p, -1.0f, 1.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, pid_update(&p, 5.0f));
}

int main(void){
    UNITY_BEGIN();
    RUN_TEST(test_proporcional);
    RUN_TEST(test_saturacao);
    return UNITY_END();
}