#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA
import yaml
import threading
import sys

class GraphBuilder(Node):
    def __init__(self):
        super().__init__('graph_builder')
        
        # Sottoscrizione al click di RViz2
        self.sub = self.create_subscription(PointStamped, '/clicked_point', self.click_callback, 10)
        
        # Publisher per i marker grafici su RViz2
        self.marker_pub = self.create_publisher(MarkerArray, '/graph_markers', 10)
        
        self.graph = {}
        self.node_count = 0
        
        self.get_logger().info("=== STRUMENTO COSTRUZIONE GRAFO ===")
        self.get_logger().info("1. Usa 'Publish Point' su RViz2 per aggiungere un nodo.")
        self.get_logger().info("2. I nodi verranno nominati n1, n2, n3... e vedrai i tag su RViz2.")
        self.get_logger().info("3. Comandi da terminale: 'edge n1 n2' | 'save' | 'list' | 'exit'")
        self.get_logger().info("====================================")

    def click_callback(self, msg):
        self.node_count += 1
        node_id = f"n{self.node_count}"
        
        self.graph[node_id] = {
            'x': float(msg.point.x),
            'y': float(msg.point.y),
            'neighbors': []
        }
        print(f"\n[NODO AGGIUNTO] -> {node_id}: x={msg.point.x:.2f}, y={msg.point.y:.2f}")
        self.publish_markers()

    def add_edge(self, n1, n2):
        if n1 in self.graph and n2 in self.graph:
            if n2 not in self.graph[n1]['neighbors']:
                self.graph[n1]['neighbors'].append(n2)
            if n1 not in self.graph[n2]['neighbors']:
                self.graph[n2]['neighbors'].append(n1) # Collegamento bidirezionale
            print(f"[ARCO AGGIUNTO] -> Collegati {n1} <---> {n2}")
            self.publish_markers()
        else:
            print("[ERRORE] Uno o entrambi i nodi specificati non esistono!")

    def publish_markers(self):
        marker_array = MarkerArray()
        idx = 0
        
        for node_id, data in self.graph.items():
            # 1. Marker Sfera per il Nodo
            sphere = Marker()
            sphere.header.frame_id = "map"
            sphere.header.stamp = self.get_clock().now().to_msg()
            sphere.ns = "nodes"
            sphere.id = idx
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose.position.x = data['x']
            sphere.pose.position.y = data['y']
            sphere.pose.position.z = 0.1
            sphere.scale.x, sphere.scale.y, sphere.scale.z = 0.25, 0.25, 0.25
            sphere.color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=1.0) # Verde
            marker_array.markers.append(sphere)
            idx += 1
            
            # 2. Marker Testo per identificare il Nodo su RViz2
            text = Marker()
            text.header.frame_id = "map"
            text.header.stamp = self.get_clock().now().to_msg()
            text.ns = "labels"
            text.id = idx
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.position.x = data['x']
            text.pose.position.y = data['y']
            text.pose.position.z = 0.4 # Sollevato sopra la sfera
            text.scale.z = 0.3 # Dimensione testo
            text.text = node_id
            text.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0) # Bianco
            marker_array.markers.append(text)
            idx += 1

            # 3. Linee per gli Archi (Collegamenti)
            for neighbor in data['neighbors']:
                if neighbor > node_id: # Disegna l'arco una sola volta
                    line = Marker()
                    line.header.frame_id = "map"
                    line.header.stamp = self.get_clock().now().to_msg()
                    line.ns = "edges"
                    line.id = idx
                    line.type = Marker.LINE_STRIP
                    line.action = Marker.ADD
                    line.scale.x = 0.05 # Spessore linea
                    line.color = ColorRGBA(r=0.0, g=0.5, b=1.0, a=1.0) # Azzurro
                    
                    p1 = PointStamped().point
                    p1.x, p1.y = data['x'], data['y']
                    p2 = PointStamped().point
                    p2.x, p2.y = self.graph[neighbor]['x'], self.graph[neighbor]['y']
                    
                    line.points.append(p1)
                    line.points.append(p2)
                    marker_array.markers.append(line)
                    idx += 1

        self.marker_pub.publish(marker_array)

    def save_graph(self, filename="graph2.yaml"):
        output = {"graph": self.graph}
        with open(filename, 'w') as f:
            yaml.dump(output, f, default_flow_style=False)
        print(f"[SALVATO] Grafo scritto con successo in: {filename}")

def console_loop(node):
    """Gestisce l'input da tastiera senza bloccare i pacchetti ROS2."""
    while rclpy.ok():
        try:
            cmd = input("\nInserisci comando > ").strip().split()
            if not cmd: continue
            
            if cmd[0] == "edge" and len(cmd) == 3:
                node.add_edge(cmd[1], cmd[2])
            elif cmd[0] == "save":
                node.save_graph()
            elif cmd[0] == "list":
                print("\n--- Stato Attuale del Grafo ---")
                for k, v in node.graph.items():
                    print(f"{k}: Vicini -> {v['neighbors']}")
            elif cmd[0] == "exit":
                break
            else:
                print("Comando sconosciuto. Usa: 'edge n1 n2', 'save', 'list' o 'exit'")
        except KeyboardInterrupt:
            break
    sys.exit(0)

def main():
    rclpy.init()
    node = GraphBuilder()
    
    # Avvia la console interattiva in un thread separato
    threading.Thread(target=console_loop, args=(node,), daemon=True).start()
    
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()