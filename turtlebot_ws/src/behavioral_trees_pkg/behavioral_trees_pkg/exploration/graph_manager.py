#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import py_trees
import yaml
import math
from collections import deque
from geometry_msgs.msg import PoseStamped, Point
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA
from behavioral_trees_pkg.blackboard_keys import BlackboardKeys

class InitGraphExploration(py_trees.behaviour.Behaviour):
    """Carica il grafo diretto, calcola il nodo più vicino al robot e lo imposta come primo target."""
    def __init__(self, name="Inizializza_Grafo", filepath="graph.yaml"):
        super().__init__(name)
        self.filepath = filepath
        self.blackboard = py_trees.blackboard.Client(name=self.name)
        self.blackboard.register_key(key=BlackboardKeys.ROBOT_POSE.value, access=py_trees.common.Access.READ)
        self.blackboard.register_key(key="graph_data", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key="visited_nodes", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key="current_graph_node_id", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key="queued_path", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key=BlackboardKeys.CURRENT_EXPLORATION_POSE.value, access=py_trees.common.Access.WRITE)
        self._initialized = False

    def update(self):
        if self._initialized:
            return py_trees.common.Status.SUCCESS

        if not self.blackboard.exists(BlackboardKeys.ROBOT_POSE.value):
            self.logger.warning("In attesa del topic /amcl_pose per agganciare il grafo...")
            return py_trees.common.Status.RUNNING

        robot_pose = self.blackboard.get(BlackboardKeys.ROBOT_POSE.value)
        if not robot_pose:
            return py_trees.common.Status.RUNNING

        # 1. Carica il file YAML
        try:
            with open(self.filepath, 'r') as file:
                data = yaml.safe_load(file)
                graph = data.get('graph', {})
                self.blackboard.set("graph_data", graph)
                self.blackboard.set("visited_nodes", set())
                self.blackboard.set("queued_path", [])
        except Exception as e:
            self.logger.error(f"Errore caricamento Grafo: {e}")
            return py_trees.common.Status.FAILURE

        # 2. Trova il nodo più vicino alla ROBOT_POSE attuale
        rx = robot_pose.pose.pose.position.x
        ry = robot_pose.pose.pose.position.y
        
        closest_node_id = None
        min_dist = float('inf')

        for node_id, coords in graph.items():
            dist = math.hypot(coords['x'] - rx, coords['y'] - ry)
            if dist < min_dist:
                min_dist = dist
                closest_node_id = node_id

        # 3. Imposta il target e salva lo stato
        self.blackboard.set("current_graph_node_id", closest_node_id)
        self.blackboard.set("queued_path", [])
        self._set_target_pose(graph[closest_node_id])
        self._initialized = True
        
        self.logger.info(f"Entry point trovato: {closest_node_id} (Distanza: {min_dist:.2f}m)")
        return py_trees.common.Status.SUCCESS

    def _set_target_pose(self, node_data):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.pose.position.x = node_data['x']
        pose.pose.position.y = node_data['y']
        pose.pose.orientation.w = 1.0 
        self.blackboard.set(BlackboardKeys.CURRENT_EXPLORATION_POSE.value, pose)


class GetNextGraphNode(py_trees.behaviour.Behaviour):
    """Calcola il prossimo nodo e pubblica i Marker di Debug su RViz2."""
    def __init__(self, name="Calcola_Prossimo_Nodo_Grafo"):
        super().__init__(name)
        self.blackboard = py_trees.blackboard.Client(name=self.name)
        self.blackboard.register_key(key="graph_data", access=py_trees.common.Access.READ)
        self.blackboard.register_key(key="visited_nodes", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key="current_graph_node_id", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key="queued_path", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key=BlackboardKeys.CURRENT_EXPLORATION_POSE.value, access=py_trees.common.Access.WRITE)

    def setup(self, **kwargs):
        """Ottiene il nodo ROS da py_trees e crea il publisher visivo."""
        self.node = kwargs.get('node')
        if self.node:
            self.marker_pub = self.node.create_publisher(MarkerArray, '/exploration_graph_markers', 10)
        return True

    def update(self):
        graph = self.blackboard.get("graph_data")
        visited = self.blackboard.get("visited_nodes")
        current_id = self.blackboard.get("current_graph_node_id")
        
        if self.blackboard.exists("queued_path"):
            queued_path = self.blackboard.get("queued_path")
        else:
            queued_path = []

        # Segna visitato
        visited.add(current_id)
        self.blackboard.set("visited_nodes", visited)
        
        # Aggiorna grafica RViz2 in base allo stato attuale
        self._publish_graph_state(graph, visited, current_id)

        # Se abbiamo esplorato tutto
        if len(visited) == len(graph):
            self.logger.info("Tutti i nodi del grafo sono stati visitati. Esplorazione terminata!")
            return py_trees.common.Status.FAILURE

        # Esecuzione coda percorsi di recupero
        if queued_path:
            next_id = queued_path.pop(0)
            self.blackboard.set("queued_path", queued_path)
            self._update_and_set_target(next_id, graph)
            return py_trees.common.Status.SUCCESS

        # Logica Greedy con Grafo Diretto: Controlla solo i SUCCESSORI
        successors = graph[current_id].get('successors', [])
        unvisited_successors = [n for n in successors if n not in visited]

        if unvisited_successors:
            next_id = unvisited_successors[0]
            self._update_and_set_target(next_id, graph)
            return py_trees.common.Status.SUCCESS
        
        # Nessun successore libero. Usa la BFS
        self.logger.info(f"Vicolo cieco in {current_id}. Ricerca percorso...")
        path_to_unvisited = self._bfs_find_nearest_unvisited(current_id, graph, visited)
        
        if path_to_unvisited:
            next_id = path_to_unvisited.pop(0)
            self.blackboard.set("queued_path", path_to_unvisited)
            self._update_and_set_target(next_id, graph)
            return py_trees.common.Status.SUCCESS
        
        return py_trees.common.Status.FAILURE

    def _update_and_set_target(self, next_id, graph):
        self.blackboard.set("current_graph_node_id", next_id)
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.pose.position.x = graph[next_id]['x']
        pose.pose.position.y = graph[next_id]['y']
        pose.pose.orientation.w = 1.0 
        self.blackboard.set(BlackboardKeys.CURRENT_EXPLORATION_POSE.value, pose)
        self.logger.info(f"Prossima destinazione: {next_id}")

    def _bfs_find_nearest_unvisited(self, start_id, graph, visited):
        """BFS segue esclusivamente gli archi diretti (successors)."""
        queue = deque([[start_id]])
        seen = {start_id}

        while queue:
            path = queue.popleft()
            node = path[-1]

            if node not in visited:
                return path[1:]

            for succ in graph[node].get('successors', []):
                if succ not in seen:
                    seen.add(succ)
                    new_path = list(path)
                    new_path.append(succ)
                    queue.append(new_path)
        return []

    def _publish_graph_state(self, graph, visited, current_id):
        """Pubblica il grafo su RViz2 con i colori dello stato di esplorazione."""
        if not hasattr(self, 'marker_pub') or not self.node:
            return

        marker_array = MarkerArray()
        idx = 0
        now = self.node.get_clock().now().to_msg()
        
        for node_id, data in graph.items():
            # Scelta del Colore: ROSSO=Robot è qui | VERDE=Visitato | AZZURRO=Da visitare
            color = ColorRGBA(r=0.0, g=0.5, b=1.0, a=1.0) # Azzurro default
            if node_id == current_id:
                color = ColorRGBA(r=1.0, g=0.0, b=0.0, a=1.0) # Rosso brillante
            elif node_id in visited:
                color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=0.5) # Verde semitrasparente
                
            # Nodo Sfera
            sphere = Marker()
            sphere.header.frame_id = "map"
            sphere.header.stamp = now
            sphere.ns = "nodes_status"
            sphere.id = idx
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose.position.x = data['x']
            sphere.pose.position.y = data['y']
            sphere.pose.position.z = 0.1
            sphere.pose.orientation.w = 1.0
            sphere.scale.x, sphere.scale.y, sphere.scale.z = 0.70, 0.70, 0.70
            sphere.color = color
            marker_array.markers.append(sphere)
            idx += 1
            
            # Etichetta Nome
            text = Marker()
            text.header.frame_id = "map"
            text.header.stamp = now
            text.ns = "labels_status"
            text.id = idx
            text.type = Marker.TEXT_VIEW_FACING
            text.action = Marker.ADD
            text.pose.position.x = data['x']
            text.pose.position.y = data['y']
            text.pose.position.z = 0.4
            text.pose.orientation.w = 1.0
            text.scale.z = 0.3
            text.text = node_id
            text.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            marker_array.markers.append(text)
            idx += 1

            # Frecce Direzionali (Successori)
            for succ in data.get('successors', []):
                arrow = Marker()
                arrow.header.frame_id = "map"
                arrow.header.stamp = now
                arrow.ns = "edges_status"
                arrow.id = idx
                arrow.type = Marker.ARROW
                arrow.action = Marker.ADD
                arrow.pose.orientation.w = 1.0
                arrow.scale.x = 0.05
                arrow.scale.y = 0.1
                arrow.scale.z = 0.1
                
                # Le frecce già percorse le rendiamo grigie
                if node_id in visited and succ in visited:
                    arrow.color = ColorRGBA(r=0.5, g=0.5, b=0.5, a=0.5)
                else:
                    arrow.color = ColorRGBA(r=1.0, g=1.0, b=0.0, a=0.8) # Gialle per percorsi liberi

                p_start = Point()
                p_start.x, p_start.y, p_start.z = data['x'], data['y'], 0.1
                p_end = Point()
                p_end.x, p_end.y, p_end.z = graph[succ]['x'], graph[succ]['y'], 0.1
                
                arrow.points = [p_start, p_end]
                marker_array.markers.append(arrow)
                idx += 1

        self.marker_pub.publish(marker_array)