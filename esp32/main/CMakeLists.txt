# Merge these private requirements into the existing main-component declaration
# if that declaration already lists Harp components or other dependencies.
idf_component_register(
    SRCS "main.cpp"
    INCLUDE_DIRS "."
    PRIV_REQUIRES driver esp_driver_gpio esp_driver_gptimer esp_timer
)
