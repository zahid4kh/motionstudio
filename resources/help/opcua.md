# OPC UA Server

MotionStudio can serve the model over **OPC UA**, the standard way PLCs, HMIs and SCADA systems exchange data. A client connects to the model, reads the sensors and writes the commands while MotionStudio moves the machine. That is virtual commissioning: you test the control program and the HMI before the real machine exists.

Compared with [Modbus](help:io), there is nothing to set up per signal: every value has a **name** and a **type**, and clients can browse them.

## Set it up

1. Open **Tools › OPC UA Server…**.
2. Tick **Run the server**. The standard port is 4840. Choose **All network interfaces** if the client runs on another machine.
3. Connect the client to the endpoint the dialog shows, for example `opc.tcp://localhost:4840`. Use security **None** and **anonymous** login.
4. Press **Play** in MotionStudio, or call the **Simulation › Play** method from the client.

The status bar shows `OPC UA :4840 · 1 session` while the server runs. The server starts again with the app until you untick it.

## What a client sees

Everything is in namespace `urn:motionstudio` (index 1), under **Objects › MotionStudio**. Each node id is the name you would type in an expression:

| Folder | Nodes | Node id example | Access |
|---|---|---|---|
| Signals | every signal; a Position sensor's `x y z rx ry rz` below it | `ns=1;s=Start`, `ns=1;s=Locator.x` | **Input**: read/write, others: read |
| Actuators | `pos vel target inPosition moving atMin atMax active` of each | `ns=1;s=J1.pos` | read |
| Sequences | `running done cycles` of each | `ns=1;s=PickPlace.cycles` | read |
| PartFlow | sources' `count blocked`, sinks' `count` | `ns=1;s=Feeder.count` | read |
| Simulation | `Active`, `Running`, `Time` | `ns=1;s=/Simulation/Time` | read |

The types are **Bool** → Boolean, **Int** → Int32 and **Real** → Double. The values are in automation units, like expressions: m, deg and s.

**Simulation** also has three methods, **Play**, **Pause** and **Reset**, which do what the toolbar buttons do. They let a client run a model that nobody is clicking on, such as the headless server below.

**Export Tag List…** saves every node as CSV (NodeId, BrowsePath, DataType, Access, Description) for the mapping on the PLC side. **Copy Node IDs** copies the selected rows, and double-clicking a row copies its node id.

## How writes behave

- A client writes **Input** signals only. Writing any other node is refused with *BadNotWritable*.
- A written value is **held**, like a PLC output: it is applied again every time the simulation starts. A controller that writes only when a value changes therefore keeps its outputs after **Reset**.
- Writes are applied at the start of the next scan, one value per scan, like the Runtime tab's inputs.
- While the simulation is stopped, a node reads its held value, else its initial value (0 for anything that isn't a signal).
- The address space follows your edits. New signals, actuators and sequences appear as nodes, removed ones disappear, and subscriptions on unchanged nodes keep working.

## Free clients to try it with

- **UaExpert** (Unified Automation, available for Linux and Windows): browse the nodes, watch values and write inputs by hand.
- **FUXA**: an open-source web HMI. Draw buttons and lamps and connect them to the nodes.
- **Python** with `pip install asyncua`:

```
import asyncio
from asyncua import Client, ua

async def main():
    async with Client("opc.tcp://localhost:4840") as c:
        await c.get_node("ns=1;s=/Simulation").call_method("1:Play")
        await c.get_node("ns=1;s=Start").write_value(ua.Variant(True, ua.VariantType.Boolean))
        await asyncio.sleep(5)
        print(await c.get_node("ns=1;s=PickPlace.cycles").read_value())

asyncio.run(main())
```

A PLC connects with its OPC UA **client** function blocks (in TwinCAT, those of TF6100). Map its outputs to the model's Input nodes and its inputs to the sensor nodes.

## Headless

`motionstudio-server` serves OPC UA as well with `--opcua`:

```
motionstudio-server robot_cell.mstudio --opcua
```

`--opcua-port` picks another port, and `--any` listens on every network interface.

## Good to know

- The server has no security: no encryption and anonymous login. Keep it on **This computer only** unless you are on a network you trust.
- To expose a value that isn't a symbol (an expression), add a Derived signal for it.
