if(NOT (APP_ROBOT STREQUAL "SENTRY" AND APP_BOARD STREQUAL "CHASSIS"))
    return()
endif()
# Explicit inventory owned by this functional module.
app_module(chassis algorithm
    app_sentry_chassis.c
)
app_module(chassis runtime
    app_task_chassis.c
)


target_link_libraries(app_chassis_runtime PRIVATE app_can_api app_dbus_api app_imu_api self_app_tasks_api app_telemetry_api)

app_module(chassis port app_task_chassis_port.c)

if(TARGET app_chassis_algorithm)
    target_link_libraries(app_chassis_algorithm PRIVATE self_drv_types)
endif()
