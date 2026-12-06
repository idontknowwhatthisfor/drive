# drive: built against engine_sim's headers (one translation unit, like engine_sim).
# ENGINE_SIM is engine_simulator's folder; its meshes and engines/all.hpp are made there first.
ENGINE_SIM ?= ../engine_simulator
ENGINE_SIM_ABS := $(abspath $(ENGINE_SIM))

CXX      ?= g++
CXXFLAGS ?= -std=c++20 -O2 -Wall -Wextra
# sfml-graphics only for sf::Image in engine_sim's model.hpp (compareImages); drive draws with GL
LDLIBS   += -lsfml-audio -lsfml-graphics -lsfml-window -lsfml-system

ifeq ($(shell uname -s),Darwin)
SFML     ?= /opt/homebrew
CPPFLAGS += -DGL_SILENCE_DEPRECATION
LDLIBS   += -framework OpenGL
else
SFML     ?= /usr/local
LDLIBS   += -lGL
endif

# the mesh folder baked in for running from anywhere; --engine-sim or $$DRIVE_ENGINE_SIM override it
CPPFLAGS += -DGL_GLEXT_PROTOTYPES -I$(SFML)/include -I$(ENGINE_SIM_ABS) -DENGINE_SIM_DIR='"$(ENGINE_SIM_ABS)"'
LDFLAGS  += -L$(SFML)/lib -Wl,-rpath,$(SFML)/lib

HEADERS = $(wildcard src/*.hpp) $(wildcard $(ENGINE_SIM_ABS)/src/*.hpp) \
          $(filter-out $(ENGINE_SIM_ABS)/engines/_%,$(wildcard $(ENGINE_SIM_ABS)/engines/*/*.hpp))

.DEFAULT_GOAL := all
all: drive

# engine_sim's own make writes engines/all.hpp and builds the meshes (and its binary, which tells us
# its headers still compile). Run every time; it does nothing when all is up to date
engine-sim:
	$(MAKE) -C $(ENGINE_SIM_ABS) all

drive: drive.cpp $(HEADERS) | engine-sim
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) $< -o $@ $(LDFLAGS) $(LDLIBS)

# make run, or make run ENGINE=<id or alias>
ENGINE ?= inline4
run: all
	./drive --engine-type $(ENGINE)

clean:
	rm -f drive

.PHONY: all engine-sim run clean
