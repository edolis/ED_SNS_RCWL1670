idf_component_register(
    SRCS "ED_SNS_RCWL1670.cpp"
    INCLUDE_DIRS "."               # Header is in the same directory
    REQUIRES driver esp_timer
)