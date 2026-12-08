CXX ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall -pthread -Icommon
LDLIBS = -llgpio

all: src/door_guard src/pir_test

src/door_guard: src/door_guard.cc common/gpio.hpp common/signal_stop.hpp
	$(CXX) $(CXXFLAGS) $< -o $@ $(LDLIBS)

src/pir_test: src/pir_test.cc common/gpio.hpp common/signal_stop.hpp
	$(CXX) $(CXXFLAGS) $< -o $@ $(LDLIBS)

clean:
	rm -f src/door_guard src/pir_test

.PHONY: all clean
