// 独立脚本构建时使用（CMake 构建链 GTest::gtest_main，不需要本文件）
#include <gtest/gtest.h>

int main(int argc, char **argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
