# Tells ESP-IDF to compile main.c as part of the app
idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS ".")
