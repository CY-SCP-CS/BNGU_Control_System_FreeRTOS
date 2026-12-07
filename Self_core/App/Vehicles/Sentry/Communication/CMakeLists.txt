# The selected vehicle implements the generic CAN mapping contract.
app_module(sentry_can algorithm app_sentry_can.c)
target_link_libraries(app_sentry_can_algorithm PRIVATE app_can_api self_drv_motor_api self_drv_power_measure_api)
