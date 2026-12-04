# 具体管线：每个子目录一个静态库，靠 CoreApp 显式 register*Pipeline() 注册。
add_subdirectory(preview)
add_subdirectory(apriltag)
add_subdirectory(calibration)
