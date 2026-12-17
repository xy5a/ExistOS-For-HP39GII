include_directories(.)
#AUX_SOURCE_DIRECTORY(. DIR_vmmgr_SRCS)
ADD_LIBRARY(vmmgr ./mapList.c ./vmMgr.c ./unified_pool.c)
set_source_files_properties(./unified_pool.c PROPERTIES COMPILE_OPTIONS "-mthumb;-mthumb-interwork;-Os")
ADD_LIBRARY(quicklz ./quicklz.c)
ADD_LIBRARY(tlsf ./tlsf/tlsf.c)
ADD_LIBRARY(minilzo ./minilzo.c)
ADD_LIBRARY(vmmgr_mmu ./mmu.c)



