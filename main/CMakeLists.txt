idf_component_register(
    SRCS
        "main.c"
        "usb_descriptors.c"
        "wch_linke_usb.c"
        "wch_linke_proto.c"
    INCLUDE_DIRS
        "."
    REQUIRES
        esp_driver_gpio
        esp_driver_uart
        esp_hw_support
        esp_rom
        esp_timer
        freertos
        log
        rvswd
        espressif__esp_tinyusb
        espressif__tinyusb
)

# Guarantee linker pulls our weak TinyUSB overrides from libmain.a
target_link_libraries(${COMPONENT_LIB} INTERFACE
    "-u usbd_app_driver_get_cb"
    "-u tud_descriptor_bos_cb"
    "-u tud_vendor_control_xfer_cb"
)
