import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy
from std_msgs.msg import String
from std_msgs.msg import Float64MultiArray
import json
from collections import deque

class GraphDFSV2(Node):
    def __init__(self):
        super().__init__('graph_dfs_v2')

        qos = QoSProfile(depth=10)
        qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL

        self.subscription = self.create_subscription(
            String,
            '/map_graph',
            self.graph_callback,
            qos
        )

        self.pose_subscriber = self.create_subscription(
            Float64MultiArray,
            '/scout_pose',
            self.pose_callback,
            10
        )

        self.result_publisher = self.create_publisher(
            String,
            '/dfs_result',
            qos
        )

        self.create_timer(1.0,self.publish_dfs_result)

        self.received = False
        self.graph = {}
        self.pose_received = False
        self.start_vertex_id = False
        self.msg_out = String()

        self.scan_radius = 2
        self.min_new_cells = 1

        #graph is stored here if it arrives before the pose
        self.raw_graph = None

    def pose_callback(self, msg):
        if self.pose_received:
            return
        self.pose_received = True

        self.get_logger().info("Subscriber started")
        origin_x = int(msg.data[3])
        origin_y = int(msg.data[4])

        self.start_vertex_id = (origin_x, origin_y)
        self.get_logger().info(f'Start vertex: {self.start_vertex_id}')
        self.try_plan()    #if the graph arrived first

    #graph_callback now only stores the graph
    def graph_callback(self, msg):
        if self.received:
            return

        try:
            self.raw_graph = json.loads(msg.data)
        except Exception as e:
            self.get_logger().error(f'Failed to parse graph JSON: {e}')
            return

        if not self.pose_received:
            self.get_logger().info('Graph stored, waiting for scout pose...')
            return

        self.try_plan()

    def try_plan(self):
        if self.received or not self.pose_received or self.raw_graph is None:
            return

        try:
            self.graph = self.convert_graph(self.raw_graph)
        except Exception as e:
            self.get_logger().error(f'Failed to convert graph: {e}')
            return

        self.received = True
        vertex_ids, centers = self.dfs_graph(self.graph, self.start_vertex_id)

        self.get_logger().info(f'vertex_ids: {vertex_ids}')
        #self.get_logger().info(f'centers: {centers}')

        self.msg_out.data = json.dumps({'vertex_ids': vertex_ids, 'centers': centers})

    def publish_dfs_result(self):
        self.result_publisher.publish(self.msg_out)

    def convert_graph(self, raw_graph):     #converts json-loaded graph into a dict
        graph = {}

        for key, info in raw_graph.items():
            row, col = map(int, key.split(','))
            vertex_id = (row, col)
            graph[vertex_id] = {
                'occupancy': info['occupancy'],
                'visited': info.get('visited', False),
                'x_center': info['x_center'],
                'y_center': info['y_center'],
                'neighbors': [tuple(n) for n in info['neighbors']]
            }
        return graph

    def dfs_graph(self, graph, start_vertex_id):

        stack = deque([start_vertex_id])
        vertex_ids = []
        centers = []
        while stack:
            current_id = stack.pop()
            if graph[current_id]["visited"]:
                continue
            graph[current_id]["visited"] = True
            if graph[current_id]["occupancy"] != 0:
                continue

            vertex_ids.append(current_id)
            centers.append((graph[current_id]["x_center"], graph[current_id]["y_center"]))

            for neighbor_id in graph[current_id]["neighbors"]:
                if not graph[neighbor_id]["visited"]:
                    stack.append(neighbor_id)

        vertex_ids, centers = self.prune(graph, vertex_ids, centers)
        #go back to the start
        vertex_ids.append(start_vertex_id)
        centers.append((graph[start_vertex_id]["x_center"], graph[start_vertex_id]["y_center"]))
        vertex_ids, centers = self.remove_straight_points(graph, vertex_ids, centers)
        return vertex_ids, centers

    def prune(self, graph, vertex_ids, centers):
        if not vertex_ids:
            return [], []

        r = self.scan_radius
        k = self.min_new_cells

        start = vertex_ids[0]
        seen = self.scanned_from(graph, start, r)
        kept_ids = [start]
        kept_centers = [centers[0]]
        last = start

        for cell, center in zip(vertex_ids[1:], centers[1:]):
            new_cells = self.scanned_from(graph, cell, r) - seen
            if len(new_cells) < k:
                continue   
            kept_ids.append(cell)
            kept_centers.append(center)

            #count what gets scanned while driving from the last stop to this one
            for p in self.path_between(graph, last, cell):
                seen |= self.scanned_from(graph, p, r)
            last = cell

        unscanned = set(vertex_ids) - seen
        self.get_logger().info(
            f'Prune: {len(vertex_ids)} -> {len(kept_ids)} '
            f'{len(unscanned)} reachable cells left unscanned'
        )
        return kept_ids, kept_centers


    def is_free(self, graph, cell):
        return cell in graph and graph[cell]["occupancy"] == 0

    def scanned_from(self, graph, cell, radius):
        #free cells reachable within certain grid steps of a cell
        scanned = {cell}
        frontier = deque([(cell, 0)])
        while frontier:
            current, depth = frontier.popleft()
            if depth == radius:
                continue
            for n in graph[current]["neighbors"]:
                if n not in scanned and self.is_free(graph, n):
                    scanned.add(n)
                    frontier.append((n, depth + 1))
        return scanned

    #path_between route the robot will drive between two stops
    #the grids it passes along the way can be counted as scanned. 
    #It's used only for planning which stops to keep, not for actual navigation
    def path_between(self, graph, a, b):
        came_from = {a: None}
        frontier = deque([a])
        while frontier:
            current = frontier.popleft()
            if current == b:
                break
            for n in graph[current]["neighbors"]:
                if n not in came_from and self.is_free(graph, n):
                    came_from[n] = current
                    frontier.append(n)

        if b not in came_from:
            return [b]
        path = []
        node = b
        while node is not None:
            path.append(node)
            node = came_from[node]
        path.reverse()
        return path

    def remove_straight_points(self, graph, vertex_ids, centers):
        if len(vertex_ids) <= 2:
            return vertex_ids[:], centers[:]

        kept_ids = [vertex_ids[0]]
        kept_centers = [centers[0]]

        for i in range(1, len(vertex_ids) - 1):
            prev_id = kept_ids[-1]
            curr_id = vertex_ids[i]
            next_id = vertex_ids[i + 1]

            if self.on_straight_line(graph, prev_id, curr_id, next_id):
                continue

            kept_ids.append(curr_id)
            kept_centers.append(centers[i])

        kept_ids.append(vertex_ids[-1])
        kept_centers.append(centers[-1])

        self.get_logger().info(f'Straight-line removal: {len(vertex_ids) - 1} -> {len(kept_ids) - 1} stops')

        return kept_ids, kept_centers

    def on_straight_line(self, graph, a, b, c):
        if a[0] == b[0] == c[0]:
            lo, hi = sorted((a[1], c[1]))
            if not lo < b[1] < hi:
                return False
            line = [(a[0], col) for col in range(lo, hi + 1)]
        elif a[1] == b[1] == c[1]:
            lo, hi = sorted((a[0], c[0]))
            if not lo < b[0] < hi:
                return False
            line = [(row, a[1]) for row in range(lo, hi + 1)]
        else:
            return False

        return all(self.is_free(graph, cell) for cell in line)

def main(args=None):
    rclpy.init(args=args)
    node = GraphDFSV2()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()