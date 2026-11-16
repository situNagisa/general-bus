CXX      ?= clang++
STDEXEC  ?= $(HOME)/stdexec/include
NAGISA_ROOT ?= $(HOME)/nagisa
CXXFLAGS ?= -std=c++26 -O2 -Wall -Wextra
CPPFLAGS += -I../../include -I$(STDEXEC) -I$(NAGISA_ROOT)/include

link: main.cpp $(wildcard ../../include/ibus/link/*.hpp)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) main.cpp -o $@

clean:
	rm -f link

.PHONY: clean
