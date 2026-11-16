CXX      ?= g++
STDEXEC  ?= $(HOME)/stdexec/include
CXXFLAGS ?= -std=c++26 -O3 -march=native -Wall -Wextra
NAGISA_ROOT ?= $(HOME)/nagisa
CPPFLAGS += -I../../include -I$(STDEXEC) -I$(NAGISA_ROOT)/include
LDLIBS   += -libverbs

rdma: main.cpp $(wildcard ../../include/ibus/*.hpp)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) main.cpp -o $@ $(LDLIBS)

clean:
	rm -f rdma

.PHONY: clean
