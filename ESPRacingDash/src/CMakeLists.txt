SET(SOURCES screens/ui_screen1.c
    ui.c
    components/ui_comp_hook.c
    ui_helpers.c
    fonts/ui_font_roboto1_350.c
    fonts/ui_font_roboto1_200.c
    fonts/ui_font_roboto1_150.c)

add_library(ui ${SOURCES})
target_include_directories(ui PUBLIC ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_SOURCE_DIR}/components/lvgl__lvgl)

# Make generated UI sources see ESP-IDF sdkconfig/LVGL Kconfig defines
# so generated fonts requiring LV_FONT_FMT_TXT_LARGE compile correctly.
target_compile_definitions(ui PUBLIC ESP_PLATFORM)

# Link SquareLine UI library against the LVGL component so its headers and symbols are available
idf_component_get_property(lvgl_lib lvgl__lvgl COMPONENT_LIB)
target_link_libraries(ui PUBLIC ${lvgl_lib})
