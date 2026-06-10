#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import py_trees
import yaml
import math
from collections import deque
from geometry_msgs.msg import PoseStamped
from behavioral_trees_pkg.blackboard_keys import BlackboardKeys

class InitGraphExploration(py_trees.behaviour.Behaviour):
    """Carica il grafo, calcola il nodo più vicino al robot e lo imposta come primo target."""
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
    """Calcola il prossimo nodo da visitare navigando il grafo."""
    def __init__(self, name="Calcola_Prossimo_Nodo_Grafo"):
        super().__init__(name)
        self.blackboard = py_trees.blackboard.Client(name=self.name)
        # Registra le chiavi necessarie
        self.blackboard.register_key(key="graph_data", access=py_trees.common.Access.READ)
        self.blackboard.register_key(key="visited_nodes", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key="current_graph_node_id", access=py_trees.common.Access.WRITE)
        self.blackboard.register_key(key="queued_path", access=py_trees.common.Access.WRITE) # Coda per i percorsi multi-nodo
        self.blackboard.register_key(key=BlackboardKeys.CURRENT_EXPLORATION_POSE.value, access=py_trees.common.Access.WRITE)

    def update(self):
        graph = self.blackboard.get("graph_data")
        visited = self.blackboard.get("visited_nodes")
        current_id = self.blackboard.get("current_graph_node_id")
        
        # Controllo di sicurezza per le chiavi non inizializzate
        if self.blackboard.exists("queued_path"):
            queued_path = self.blackboard.get("queued_path")
        else:
            queued_path = []

        # Segna il nodo corrente come visitato (siamo appena arrivati qui)
        visited.add(current_id)
        self.blackboard.set("visited_nodes", visited)

        # Se abbiamo già esplorato tutto
        if len(visited) == len(graph):
            self.logger.info("Tutti i nodi del grafo sono stati visitati. Esplorazione terminata!")
            return py_trees.common.Status.FAILURE

        # Se stiamo seguendo un percorso pre-calcolato per uscire da un vicolo cieco
        if queued_path:
            next_id = queued_path.pop(0)
            self.blackboard.set("queued_path", queued_path)
            self._update_and_set_target(next_id, graph)
            return py_trees.common.Status.SUCCESS

        # Logica Greedy: Cerca un vicino non visitato
        neighbors = graph[current_id]['neighbors']
        unvisited_neighbors = [n for n in neighbors if n not in visited]

        if unvisited_neighbors:
            # Sceglie il primo vicino non visitato (si potrebbe ottimizzare scegliendo il più vicino)
            next_id = unvisited_neighbors[0]
            self._update_and_set_target(next_id, graph)
            return py_trees.common.Status.SUCCESS
        
        # DEAD END: Nessun vicino libero. Usiamo BFS per trovare il percorso verso il nodo non visitato più vicino
        self.logger.info(f"Vicolo cieco in {current_id}. Ricalcolo rotta sul grafo...")
        path_to_unvisited = self._bfs_find_nearest_unvisited(current_id, graph, visited)
        
        if path_to_unvisited:
            next_id = path_to_unvisited.pop(0) # Il primo passo da fare
            self.blackboard.set("queued_path", path_to_unvisited) # Salva il resto del percorso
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
        """Ricerca Breadth-First per trovare il percorso più corto verso un nodo non visitato."""
        queue = deque([[start_id]])
        seen = {start_id}

        while queue:
            path = queue.popleft()
            node = path[-1]

            if node not in visited:
                return path[1:] # Ritorna il percorso escludendo il nodo di partenza

            for neighbor in graph[node]['neighbors']:
                if neighbor not in seen:
                    seen.add(neighbor)
                    new_path = list(path)
                    new_path.append(neighbor)
                    queue.append(new_path)
        return []