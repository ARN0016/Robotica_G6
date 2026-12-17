# Sources set
LIST(APPEND SOURCES
  ../src/specificworker.cpp
  ../src/simple_dwa.cpp
  ../src/localizer.cpp
  ../src/corner_detector.cpp
  ../src/room_layout.cpp
)

# Headers set
LIST(APPEND HEADERS
  ../src/specificworker.h
  ../src/simple_dwa.h
  ../src/localizer.h
  ../src/corner_detector.h
  ../src/room_layout.h
  ../src/localization_types.h
)


LIST(APPEND LIBS ${LIBS})

add_compile_options(
    -O3 
    -march=native 
    -flto=auto
    -fno-plt
)
add_definitions(-DNDEBUG -fmax-errors=1)
add_link_options(-flto=auto)

