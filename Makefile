CXX      ?= g++
STD      ?= -std=c++17
CXXFLAGS ?= -O3 -march=native $(STD) -Wall -Wextra -pthread

ifeq ($(OS),Windows_NT)
  EXE        := .exe
  WIN_LD     := -static
  PYTHON     ?= py
  DEMO_OUT   := results/demo_out.json
  RUN_TARGET := solver\nester.exe
  RM_TARGET  := $(PYTHON) -c "import os; p='solver/nester.exe'; os.path.exists(p) and os.remove(p)"
  MANIFEST_PATH := $(shell $(CXX) -print-file-name=default-manifest.o)
  ifneq ($(words $(MANIFEST_PATH)),1)
    SPECS_DIR := $(or $(TEMP),$(TMP))
    SPECS_FILE := $(SPECS_DIR)/vainest_winlibs.specs
    WIN_LD     += "-specs=$(SPECS_FILE)"
  endif
else
  EXE        :=
  WIN_LD     :=
  PYTHON     ?= python3
  DEMO_OUT   := /tmp/out.json
  RUN_TARGET := ./solver/nester
  RM_TARGET  := rm -f solver/nester
endif

TARGET := solver/nester$(EXE)
SRCS   := solver/nester.cpp
HDRS   := $(wildcard solver/*.hpp)

define ENSURE_SPECS
$(if $(SPECS_FILE),$(PYTHON) -c "open(r'$(SPECS_FILE)','w').write('*endfile:\n%{mdaz-ftz:crtfastmath.o%s;Ofast|ffast-math|funsafe-math-optimizations:%{!shared:%{!mno-daz-ftz:crtfastmath.o%s}}} %{fvtable-verify=none:%s;fvtable-verify=preinit:vtv_end.o%s;fvtable-verify=std:vtv_end.o%s} crtend.o%s\n')")
endef

$(TARGET): $(SRCS) $(HDRS)
	$(ENSURE_SPECS)
	$(CXX) $(CXXFLAGS) $(WIN_LD) -o $@ $(SRCS)

# Portable build (no -march=native) for CI / grading machines
portable: $(SRCS) $(HDRS)
	$(ENSURE_SPECS)
	$(CXX) -O3 $(STD) -Wall -Wextra -pthread $(WIN_LD) -o $(TARGET) $(SRCS)

demo: $(TARGET)
	$(RUN_TARGET) data/samples/set_000000.json $(DEMO_OUT) --time 30
	$(PYTHON) checker/check.py data/samples/set_000000.json $(DEMO_OUT)

clean:
	$(RM_TARGET)

.PHONY: portable demo clean
