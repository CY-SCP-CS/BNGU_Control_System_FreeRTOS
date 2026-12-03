add_subdirectory(Shoot)
if(NOT (APP_ROBOT STREQUAL "SENTRY" AND APP_BOARD STREQUAL "GIMBAL"))
    return()
endif()
# Explicit inventory owned by this functional module.
app_module(gimbal algorithm
    app_sentry_gimbal.c
)
app_module(gimbal runtime
    app_task_gimbal.c
)


target_link_libraries(app_gimbal_runtime PRIVATE app_can_api app_dbus_api app_imu_api self_app_tasks_api app_shoot_api app_telemetry_api)

app_module(gimbal port app_task_gimbal_port.c)

if(TARGET app_gimbal_algorithm)
    target_link_libraries(app_gimbal_algorithm PRIVATE self_drv_types)
endif()
