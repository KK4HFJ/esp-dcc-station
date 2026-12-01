idf_component_register(SRCS "scheduler.c" "station.c" "tracks.c" "prog.c"
                       INCLUDE_DIRS "include"
                       REQUIRES dcc_core
                       LDFRAGMENTS "linker.lf")
