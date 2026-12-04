# flightgear-mcp

An MCP server in C++ that lets an AI model fly a plane in [FlightGear](https://www.flightgear.org/).

The model can read the whole state of the aircraft (position, attitude, speeds, engine, fuel, where the controls are) and move the stick, rudder, throttle and brakes. It can also set any property in the sim, and eventually start the engine and take off.

## How it works

```
MCP client  <-- stdio -->  server_flightgear  <--- UDP 5600: state, 30 Hz ------  FlightGear
                                              ---- UDP 5601: flight controls --->
                                              ---- telnet 10500: set / get ----->
```

FlightGear has a "generic protocol" option: you write an xml file that says which properties to send, and it sends them over a socket. `protocol/mcp.xml` makes it send one CSV line with 46 values, 30 times a second. A thread in the server reads them and keeps the last one, so `get_state` answers right away.

The flight controls go back the same way, over UDP. Everything else is set through FlightGear's telnet, and the server reads the property back after setting it, so the model knows if it really changed.

The MCP side is [cpp-mcp](https://github.com/hkr04/cpp-mcp) in stdio mode.

## Tools

| Tool | What it does |
|---|---|
| `get_state` | The last frame from FlightGear, as JSON |
| `set_flight_controls` | Elevator, aileron, rudder, throttle and both toe brakes |
| `set_property` | Sets any property and returns the value FlightGear has after it |

## Setup

1. Build using `make`

2. Copy `protocol/mcp.xml` to the `Protocol` folder in FlightGear's data folder (`$FG_ROOT/Protocol`).

3. Start FlightGear with these options (in the launcher they go in Settings > Additional Settings):

   ```
   --generic=socket,out,30,127.0.0.1,5600,udp,mcp
   --generic=socket,in,30,127.0.0.1,5601,udp,mcp
   --telnet=socket,bi,60,127.0.0.1,10500,tcp
   ```

4. Add the server to your MCP client :

   Claude Code's config (found at ```~/.claude.json```)

   ```json
   {
     "mcpServers": {
       "flightgear": { "command": "/full/path/to/server_flightgear" }
     }
   }
   ```

Only one copy of the server can listen on port 5600. If two clients start it, the second one prints `bind failed` and gets no data.

## Status

Starting the engine by the checklists and taking off works. landing doesn't. 
The problem is reaction time of remote-models : delay between each tool takes a few seconds. 
Found a workaround for now - to let the model pause the sim (`/sim/freeze/master`) while it thinks. Helps it survive :]

TODO - run on local LLM
