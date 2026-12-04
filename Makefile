MCP = third_party/cpp-mcp

server_flightgear: src/* $(MCP)/src/* $(MCP)/include/* Makefile
	g++ -g -I$(MCP)/include -I$(MCP)/common -DMCP_MAX_SESSIONS=10 -DMCP_SESSION_TIMEOUT=30 src/*.cpp $(MCP)/src/*.cpp -o server_flightgear -latomic

clean:
	rm -f server_flightgear
