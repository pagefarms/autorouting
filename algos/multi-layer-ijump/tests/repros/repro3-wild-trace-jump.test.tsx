import { MultilayerIjump } from "algos/multi-layer-ijump/MultilayerIjump"
import { getDebugSvg } from "algos/infinite-grid-ijump-astar/tests/fixtures/get-debug-svg"
import { expect, test } from "bun:test"
import type { AnyCircuitElement } from "circuit-json"
import type { SimpleRouteJson } from "solver-utils"

// Reduced from issue #92: after a blocked left move, the solver used to add
// a long downward jump even though the goal is upward.
const issue92Input = {
  layerCount: 2,
  minTraceWidth: 0.1,
  bounds: {
    minX: -7,
    maxX: 1,
    minY: -5,
    maxY: 5,
  },
  obstacles: [
    {
      type: "rect",
      layers: ["top"],
      center: { x: -2, y: 0 },
      width: 1,
      height: 2,
      connectedTo: ["blocker"],
    },
  ],
  connections: [
    {
      name: "issue92_cc2_escape",
      pointsToConnect: [
        { x: 0, y: 0, layer: "top", pcb_port_id: "pcb_port_start" },
        { x: -6, y: 4, layer: "top", pcb_port_id: "pcb_port_goal" },
      ],
    },
  ],
} satisfies SimpleRouteJson

const issue92InputCircuitJson: AnyCircuitElement[] = [
  {
    type: "pcb_board",
    pcb_board_id: "issue92_board",
    center: { x: -3, y: 0 },
    width: 8,
    height: 10,
    thickness: 1.4,
    num_layers: 2,
    material: "fr4",
  },
  {
    type: "pcb_smtpad",
    pcb_smtpad_id: "issue92_obstacle",
    pcb_component_id: "issue92_blocker",
    shape: "rect",
    x: -2,
    y: 0,
    width: 1,
    height: 2,
    layer: "top",
    port_hints: ["blocker"],
  },
  {
    type: "pcb_smtpad",
    pcb_smtpad_id: "issue92_start_pad",
    pcb_component_id: "issue92_start",
    shape: "rect",
    x: 0,
    y: 0,
    width: 0.4,
    height: 0.4,
    layer: "top",
    port_hints: ["start"],
  },
  {
    type: "pcb_smtpad",
    pcb_smtpad_id: "issue92_goal_pad",
    pcb_component_id: "issue92_goal",
    shape: "rect",
    x: -6,
    y: 4,
    width: 0.4,
    height: 0.4,
    layer: "top",
    port_hints: ["goal"],
  },
  {
    type: "pcb_port",
    pcb_port_id: "pcb_port_start",
    pcb_component_id: "issue92_start",
    layers: ["top"],
    x: 0,
    y: 0,
  },
  {
    type: "pcb_port",
    pcb_port_id: "pcb_port_goal",
    pcb_component_id: "issue92_goal",
    layers: ["top"],
    x: -6,
    y: 4,
  },
]

test("repro3 issue92 does not add an opposite-direction infinite jump", () => {
  const autorouter = new MultilayerIjump({
    input: issue92Input,
    debug: true,
  })
  const connection = issue92Input.connections[0]
  autorouter.obstacles = autorouter.createObstacleList({
    connection,
    obstaclesFromTraces: [],
  })
  autorouter.startNode = autorouter.getStartNode(connection)
  autorouter.goalPoint = {
    ...connection.pointsToConnect[1],
    l: autorouter.layerToIndex(connection.pointsToConnect[1].layer),
  }

  const blockedLeftNeighbor = autorouter
    .getNeighbors(autorouter.startNode)
    .find((neighbor) => neighbor.obstacleHit && neighbor.x < 0)

  expect(blockedLeftNeighbor).toBeDefined()

  const neighborsAfterObstacleHit = autorouter.getNeighbors({
    ...blockedLeftNeighbor!,
    g: 0,
    h: 0,
    f: 0,
    nodesInPath: 1,
    parent: autorouter.startNode,
  })

  const awayFromGoalYDistances = neighborsAfterObstacleHit
    .filter((neighbor) => neighbor.y < blockedLeftNeighbor!.y)
    .map((neighbor) => blockedLeftNeighbor!.y - neighbor.y)

  expect(Math.max(...awayFromGoalYDistances)).toBeLessThan(2.1)

  const debugAutorouter = new MultilayerIjump({
    input: issue92Input,
    debug: true,
    isRemovePathLoopsEnabled: true,
  })
  const solution = debugAutorouter.solveAndMapToTraces()

  expect(solution).toHaveLength(1)
  expect(
    getDebugSvg({
      inputCircuitJson: issue92InputCircuitJson,
      autorouter: debugAutorouter,
      solution,
      rowHeight: 12,
      colWidth: 10,
      colCount: 4,
    }),
  ).toMatchSvgSnapshot(import.meta.path)
})
