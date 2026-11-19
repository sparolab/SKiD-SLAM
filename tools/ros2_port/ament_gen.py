"""Write ament_cmake CMakeLists.txt + package.xml for a ported library/executable package."""
import sys, json
def gen(path, name, lib_srcs, deps, sys_deps=(), exes=(), lang='CXX', extra=''):
    ament = [d for d in deps]
    fp = '\n'.join(f'find_package({d} REQUIRED)' for d in ament + list(sys_deps))
    libblock = ''
    if lib_srcs:
        libblock = f'''add_library(${{PROJECT_NAME}} SHARED {' '.join(lib_srcs)})
target_include_directories(${{PROJECT_NAME}} PUBLIC $<BUILD_INTERFACE:${{CMAKE_CURRENT_SOURCE_DIR}}/include> $<INSTALL_INTERFACE:include> ${{PCL_INCLUDE_DIRS}})
target_link_libraries(${{PROJECT_NAME}} ${{PCL_LIBRARIES}} ${{EXTRA_LIBS}})
{f"ament_target_dependencies(${{PROJECT_NAME}} {' '.join(ament)})" if ament else ''}
install(TARGETS ${{PROJECT_NAME}} EXPORT export_${{PROJECT_NAME}} LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_${{PROJECT_NAME}} HAS_LIBRARY_TARGET)'''
    exeblock = ''
    for exe, srcs in exes:
        exeblock += f'''
add_executable({exe} {' '.join(srcs)})
target_include_directories({exe} PRIVATE ${{CMAKE_CURRENT_SOURCE_DIR}}/include ${{PCL_INCLUDE_DIRS}})
target_link_libraries({exe} {"${PROJECT_NAME}" if lib_srcs else ""} ${{PCL_LIBRARIES}} ${{EXTRA_LIBS}})
{f"ament_target_dependencies({exe} {' '.join(ament)})" if ament else ''}
install(TARGETS {exe} DESTINATION lib/${{PROJECT_NAME}})'''
    open(f'{path}/CMakeLists.txt', 'w').write(f'''cmake_minimum_required(VERSION 3.8)
project({name})
# ROS 2 (ament) build of the GBPlanner port; sources are the ROS 1 ones with the ROS API ported.
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
add_compile_options(-Wall -Wno-sign-compare -Wno-unused-variable -Wno-unused-but-set-variable -Wno-format -Wno-unused-parameter -Wno-reorder -Werror=return-type)
find_package(ament_cmake REQUIRED)
{fp}
set(EXTRA_LIBS "")
{extra}
{libblock}
{exeblock}
install(DIRECTORY include/ DESTINATION include OPTIONAL)
ament_export_include_directories(include)
{f"ament_export_dependencies({' '.join(ament)})" if ament else ''}
ament_package()
''')
    open(f'{path}/package.xml', 'w').write(f'''<?xml version="1.0"?>
<package format="3">
  <name>{name}</name>
  <version>0.0.0</version>
  <description>{name} (GBPlanner ROS 2 port)</description>
  <maintainer email="hg.kim@inha.edu">Hogyun Kim</maintainer>
  <license>BSD-3-Clause</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
{chr(10).join(f"  <depend>{d}</depend>" for d in ament)}
  <export><build_type>ament_cmake</build_type></export>
</package>
''')
if __name__ == '__main__':
    gen(**json.loads(sys.argv[1]))
