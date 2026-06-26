import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from matplotlib.patches import Circle, FancyArrowPatch, Rectangle
from matplotlib.collections import LineCollection
import random

# Simulation parameters
NUM_NODES = 50
AREA_SIZE = 100  # 100m x 100m
BS_POSITION = (50, 50)  # Base Station at center
INITIAL_ENERGY = 0.5  # Joules

# Energy model constants
E_ELEC = 50e-9  # 50 nJ/bit
E_AMP = 100e-12  # 100 pJ/bit/m^2
PACKET_SIZE = 4000  # bits

class Node:
    def __init__(self, id, x, y):
        self.id = id
        self.x = x
        self.y = y
        self.energy = INITIAL_ENERGY
        self.is_alive = True
        self.is_ch = False  # Cluster Head
        self.cluster_id = -1
        
    def distance_to(self, other):
        if isinstance(other, tuple):
            return np.sqrt((self.x - other[0])**2 + (self.y - other[1])**2)
        return np.sqrt((self.x - other.x)**2 + (self.y - other.y)**2)
    
    def transmit_energy(self, distance):
        """Energy consumed for transmission"""
        return (E_ELEC + E_AMP * distance**2) * PACKET_SIZE
    
    def receive_energy(self):
        """Energy consumed for reception"""
        return E_ELEC * PACKET_SIZE
    
    def consume_energy(self, amount):
        self.energy -= amount
        if self.energy <= 0:
            self.energy = 0
            self.is_alive = False

class PEGASISProtocol:
    def __init__(self, nodes):
        self.nodes = nodes
        self.chain = []
        self.leader_index = 0
        self.round = 0
        
    def build_chain(self):
        """Build greedy chain starting from farthest node"""
        alive_nodes = [n for n in self.nodes if n.is_alive]
        if len(alive_nodes) == 0:
            return
        
        # Start from node farthest from BS
        distances = [(n.distance_to(BS_POSITION), n) for n in alive_nodes]
        distances.sort(reverse=True)
        
        chain = [distances[0][1]]
        unvisited = set(alive_nodes) - {distances[0][1]}
        
        while unvisited:
            current = chain[-1]
            nearest = min(unvisited, key=lambda n: current.distance_to(n))
            chain.append(nearest)
            unvisited.remove(nearest)
        
        self.chain = chain
    
    def select_leader(self):
        """Rotate leader along the chain"""
        if len(self.chain) == 0:
            return None
        self.leader_index = self.round % len(self.chain)
        return self.chain[self.leader_index]
    
    def execute_round(self):
        """Execute one communication round"""
        self.round += 1
        
        # Rebuild chain every 10 rounds or when needed
        if self.round % 10 == 1 or len(self.chain) == 0:
            self.build_chain()
        
        if len(self.chain) == 0:
            return False
        
        # Select leader
        leader = self.select_leader()
        if leader is None:
            return False
        
        # Data transmission along chain
        for i in range(len(self.chain) - 1):
            sender = self.chain[i]
            receiver = self.chain[i + 1]
            
            if sender.is_alive and receiver.is_alive:
                dist = sender.distance_to(receiver)
                sender.consume_energy(sender.transmit_energy(dist))
                receiver.consume_energy(receiver.receive_energy())
        
        # Leader sends to BS
        if leader.is_alive:
            dist = leader.distance_to(BS_POSITION)
            leader.consume_energy(leader.transmit_energy(dist))
        
        return True

class LEACHProtocol:
    def __init__(self, nodes, p=0.1):
        self.nodes = nodes
        self.p = p  # Desired percentage of cluster heads
        self.round = 0
        self.clusters = {}
        self.cluster_heads = []
        
    def select_cluster_heads(self):
        """Select cluster heads based on LEACH algorithm"""
        self.cluster_heads = []
        threshold = self.p / (1 - self.p * (self.round % int(1/self.p)))
        
        for node in self.nodes:
            node.is_ch = False
            if node.is_alive:
                if random.random() < threshold:
                    node.is_ch = True
                    self.cluster_heads.append(node)
        
        # Ensure at least one CH
        if len(self.cluster_heads) == 0:
            alive = [n for n in self.nodes if n.is_alive]
            if alive:
                ch = random.choice(alive)
                ch.is_ch = True
                self.cluster_heads.append(ch)
    
    def form_clusters(self):
        """Assign nodes to nearest cluster head"""
        self.clusters = {ch.id: [] for ch in self.cluster_heads}
        
        for node in self.nodes:
            if node.is_alive and not node.is_ch:
                if len(self.cluster_heads) > 0:
                    nearest_ch = min(self.cluster_heads, key=lambda ch: node.distance_to(ch))
                    self.clusters[nearest_ch.id].append(node)
                    node.cluster_id = nearest_ch.id
    
    def execute_round(self):
        """Execute one communication round"""
        self.round += 1
        
        # Setup phase
        self.select_cluster_heads()
        self.form_clusters()
        
        if len(self.cluster_heads) == 0:
            return False
        
        # Steady-state phase
        for ch in self.cluster_heads:
            if not ch.is_alive:
                continue
            
            # Members send to CH
            for member in self.clusters.get(ch.id, []):
                if member.is_alive:
                    dist = member.distance_to(ch)
                    member.consume_energy(member.transmit_energy(dist))
                    ch.consume_energy(ch.receive_energy())
            
            # CH sends to BS
            dist = ch.distance_to(BS_POSITION)
            ch.consume_energy(ch.transmit_energy(dist))
        
        return True

def visualize_pegasis(max_rounds=50):
    """Visualize PEGASIS protocol with realistic graphics"""
    # Initialize nodes
    random.seed(42)
    nodes = []
    for i in range(NUM_NODES):
        x = random.uniform(5, AREA_SIZE - 5)
        y = random.uniform(5, AREA_SIZE - 5)
        nodes.append(Node(i, x, y))
    
    protocol = PEGASISProtocol(nodes)
    
    fig, ax = plt.subplots(1, 1, figsize=(12, 12))
    fig.patch.set_facecolor('#f0f0f0')
    
    def update(frame):
        if frame > 0:
            if not protocol.execute_round():
                return
        
        ax.clear()
        
        # Set up the plot with realistic styling
        ax.set_xlim(-2, AREA_SIZE + 2)
        ax.set_ylim(-2, AREA_SIZE + 2)
        ax.set_aspect('equal')
        ax.set_facecolor('#e8f4f8')
        
        # Add grid for realistic field representation
        ax.grid(True, alpha=0.2, linestyle='--', linewidth=0.5, color='gray')
        
        # Title and info
        alive_count = sum(1 for n in nodes if n.is_alive)
        total_energy = sum(n.energy for n in nodes)
        avg_energy = total_energy / NUM_NODES if NUM_NODES > 0 else 0
        
        title_text = f'PEGASIS Protocol Visualization\nRound: {protocol.round} | Alive Nodes: {alive_count}/{NUM_NODES} | Avg Energy: {avg_energy:.3f}J'
        ax.set_title(title_text, fontsize=16, fontweight='bold', pad=20, 
                    bbox=dict(boxstyle='round,pad=0.5', facecolor='lightblue', edgecolor='navy', linewidth=2))
        
        ax.set_xlabel('Distance (meters)', fontsize=12, fontweight='bold')
        ax.set_ylabel('Distance (meters)', fontsize=12, fontweight='bold')
        
        # Draw Base Station with antenna effect
        bs_circle = Circle(BS_POSITION, 3, color='darkred', zorder=10)
        ax.add_patch(bs_circle)
        bs_outer = Circle(BS_POSITION, 4.5, color='red', fill=False, linewidth=2, zorder=9)
        ax.add_patch(bs_outer)
        bs_signal = Circle(BS_POSITION, 6, color='red', fill=False, linewidth=1, linestyle='--', alpha=0.5, zorder=8)
        ax.add_patch(bs_signal)
        ax.plot(BS_POSITION[0], BS_POSITION[1], 'w^', markersize=8, zorder=11)
        ax.text(BS_POSITION[0], BS_POSITION[1] + 8, 'BASE\nSTATION', 
               fontsize=10, fontweight='bold', ha='center', 
               bbox=dict(boxstyle='round,pad=0.3', facecolor='white', edgecolor='red', linewidth=1.5))
        
        # Draw chain with gradient effect
        if protocol.chain and len(protocol.chain) > 1:
            for i in range(len(protocol.chain) - 1):
                n1, n2 = protocol.chain[i], protocol.chain[i + 1]
                if n1.is_alive and n2.is_alive:
                    # Chain line
                    ax.plot([n1.x, n2.x], [n1.y, n2.y], 
                           color='#3498db', alpha=0.6, linewidth=2.5, zorder=2)
                    
                    # Directional arrow
                    dx = n2.x - n1.x
                    dy = n2.y - n1.y
                    mid_x = n1.x + dx * 0.5
                    mid_y = n1.y + dy * 0.5
                    arrow = FancyArrowPatch((mid_x - dx*0.1, mid_y - dy*0.1), 
                                          (mid_x + dx*0.1, mid_y + dy*0.1),
                                          arrowstyle='->', mutation_scale=20,
                                          color='#2980b9', linewidth=2, zorder=3)
                    ax.add_patch(arrow)
        
        # Draw leader to BS connection with special effect
        if protocol.chain:
            leader = protocol.chain[protocol.leader_index]
            if leader.is_alive:
                # Pulsating transmission line
                ax.plot([leader.x, BS_POSITION[0]], [leader.y, BS_POSITION[1]], 
                       color='#e74c3c', linewidth=3, linestyle='--', 
                       alpha=0.7, zorder=4, label='Leader Transmission')
                
                # Add transmission arrow
                mid_x = (leader.x + BS_POSITION[0]) / 2
                mid_y = (leader.y + BS_POSITION[1]) / 2
                dx = BS_POSITION[0] - leader.x
                dy = BS_POSITION[1] - leader.y
                arrow = FancyArrowPatch((mid_x - dx*0.1, mid_y - dy*0.1), 
                                      (mid_x + dx*0.1, mid_y + dy*0.1),
                                      arrowstyle='->', mutation_scale=25,
                                      color='#c0392b', linewidth=2.5, zorder=5)
                ax.add_patch(arrow)
        
        # Draw nodes with detailed representation
        for node in nodes:
            if node.is_alive:
                # Energy-based color
                energy_ratio = node.energy / INITIAL_ENERGY
                
                if protocol.chain and node == protocol.chain[protocol.leader_index]:
                    # Leader node - special representation
                    # Outer glow
                    leader_glow = Circle((node.x, node.y), 2.5, color='gold', alpha=0.3, zorder=6)
                    ax.add_patch(leader_glow)
                    # Main circle
                    leader_circle = Circle((node.x, node.y), 1.5, color='#f39c12', edgecolor='#d68910', linewidth=3, zorder=7)
                    ax.add_patch(leader_circle)
                    # Star symbol
                    ax.plot(node.x, node.y, '*', color='white', markersize=20, zorder=8)
                    # Label
                    ax.text(node.x, node.y - 4, f'LEADER\nID:{node.id}', 
                           fontsize=8, fontweight='bold', ha='center',
                           bbox=dict(boxstyle='round,pad=0.2', facecolor='gold', edgecolor='orange', linewidth=1))
                else:
                    # Regular node
                    # Energy indicator circle (background)
                    if energy_ratio > 0.7:
                        color = '#27ae60'  # Green
                    elif energy_ratio > 0.4:
                        color = '#f39c12'  # Orange
                    else:
                        color = '#e74c3c'  # Red
                    
                    node_circle = Circle((node.x, node.y), 1.2, color=color, 
                                       edgecolor='black', linewidth=1.5, zorder=6)
                    ax.add_patch(node_circle)
                    
                    # Energy bar inside node
                    ax.plot(node.x, node.y, 'o', color='white', markersize=4, zorder=7)
                    
                    # Node ID
                    ax.text(node.x, node.y - 2.5, f'{node.id}', 
                           fontsize=7, ha='center', 
                           bbox=dict(boxstyle='round,pad=0.15', facecolor='white', 
                                   edgecolor='black', linewidth=0.5, alpha=0.8))
                    
                    # Energy percentage
                    energy_pct = int(energy_ratio * 100)
                    ax.text(node.x + 2, node.y + 2, f'{energy_pct}%', 
                           fontsize=6, color=color, fontweight='bold')
                    
            else:
                # Dead node representation
                ax.plot(node.x, node.y, 'x', color='gray', markersize=10, 
                       markeredgewidth=2, alpha=0.5, zorder=6)
                dead_circle = Circle((node.x, node.y), 1.2, color='lightgray', 
                                   edgecolor='gray', linewidth=1, linestyle='--', 
                                   fill=False, alpha=0.5, zorder=5)
                ax.add_patch(dead_circle)
                ax.text(node.x, node.y - 2.5, 'DEAD', fontsize=6, ha='center', 
                       color='gray', style='italic')
        
        # Legend with realistic icons
        from matplotlib.lines import Line2D
        legend_elements = [
            Line2D([0], [0], marker='o', color='w', markerfacecolor='#27ae60', 
                   markersize=10, label='High Energy (>70%)', markeredgecolor='black'),
            Line2D([0], [0], marker='o', color='w', markerfacecolor='#f39c12', 
                   markersize=10, label='Medium Energy (40-70%)', markeredgecolor='black'),
            Line2D([0], [0], marker='o', color='w', markerfacecolor='#e74c3c', 
                   markersize=10, label='Low Energy (<40%)', markeredgecolor='black'),
            Line2D([0], [0], marker='*', color='gold', markersize=15, 
                   label='Current Leader', markeredgecolor='orange', markeredgewidth=2),
            Line2D([0], [0], color='#3498db', linewidth=2.5, label='Data Chain'),
            Line2D([0], [0], color='#e74c3c', linewidth=3, linestyle='--', 
                   label='Leader→BS Transmission')
        ]
        ax.legend(handles=legend_elements, loc='upper left', fontsize=9, 
                 framealpha=0.9, edgecolor='black', fancybox=True, shadow=True)
        
        # Add statistics box
        stats_text = f'Total Energy: {total_energy:.3f}J\nDead Nodes: {NUM_NODES - alive_count}\nChain Length: {len(protocol.chain)}'
        ax.text(0.02, 0.02, stats_text, transform=ax.transAxes, 
               fontsize=10, verticalalignment='bottom',
               bbox=dict(boxstyle='round,pad=0.5', facecolor='white', 
                        edgecolor='black', linewidth=1.5, alpha=0.9))
        
        plt.tight_layout()
    
    anim = animation.FuncAnimation(fig, update, frames=max_rounds, interval=800, repeat=False)
    plt.show()
    
    return anim

def visualize_leach(max_rounds=50):
    """Visualize LEACH protocol with realistic graphics"""
    # Initialize nodes
    random.seed(42)
    nodes = []
    for i in range(NUM_NODES):
        x = random.uniform(5, AREA_SIZE - 5)
        y = random.uniform(5, AREA_SIZE - 5)
        nodes.append(Node(i, x, y))
    
    protocol = LEACHProtocol(nodes)
    
    fig, ax = plt.subplots(1, 1, figsize=(12, 12))
    fig.patch.set_facecolor('#f0f0f0')
    
    # Cluster colors
    cluster_colors = ['#3498db', '#e74c3c', '#2ecc71', '#f39c12', '#9b59b6', 
                     '#1abc9c', '#34495e', '#e67e22', '#95a5a6', '#16a085']
    
    def update(frame):
        if frame > 0:
            if not protocol.execute_round():
                return
        else:
            protocol.select_cluster_heads()
            protocol.form_clusters()
        
        ax.clear()
        
        # Set up the plot
        ax.set_xlim(-2, AREA_SIZE + 2)
        ax.set_ylim(-2, AREA_SIZE + 2)
        ax.set_aspect('equal')
        ax.set_facecolor('#e8f4f8')
        
        # Grid
        ax.grid(True, alpha=0.2, linestyle='--', linewidth=0.5, color='gray')
        
        # Title and info
        alive_count = sum(1 for n in nodes if n.is_alive)
        total_energy = sum(n.energy for n in nodes)
        avg_energy = total_energy / NUM_NODES if NUM_NODES > 0 else 0
        ch_count = len([ch for ch in protocol.cluster_heads if ch.is_alive])
        
        title_text = f'LEACH Protocol Visualization\nRound: {protocol.round} | Alive: {alive_count}/{NUM_NODES} | CHs: {ch_count} | Avg Energy: {avg_energy:.3f}J'
        ax.set_title(title_text, fontsize=16, fontweight='bold', pad=20,
                    bbox=dict(boxstyle='round,pad=0.5', facecolor='lightgreen', edgecolor='darkgreen', linewidth=2))
        
        ax.set_xlabel('Distance (meters)', fontsize=12, fontweight='bold')
        ax.set_ylabel('Distance (meters)', fontsize=12, fontweight='bold')
        
        # Draw Base Station
        bs_circle = Circle(BS_POSITION, 3, color='darkred', zorder=10)
        ax.add_patch(bs_circle)
        bs_outer = Circle(BS_POSITION, 4.5, color='red', fill=False, linewidth=2, zorder=9)
        ax.add_patch(bs_outer)
        bs_signal = Circle(BS_POSITION, 6, color='red', fill=False, linewidth=1, linestyle='--', alpha=0.5, zorder=8)
        ax.add_patch(bs_signal)
        ax.plot(BS_POSITION[0], BS_POSITION[1], 'w^', markersize=8, zorder=11)
        ax.text(BS_POSITION[0], BS_POSITION[1] + 8, 'BASE\nSTATION', 
               fontsize=10, fontweight='bold', ha='center',
               bbox=dict(boxstyle='round,pad=0.3', facecolor='white', edgecolor='red', linewidth=1.5))
        
        # Draw clusters
        for idx, ch in enumerate(protocol.cluster_heads):
            if not ch.is_alive:
                continue
            
            cluster_color = cluster_colors[idx % len(cluster_colors)]
            
            # Draw cluster area (coverage circle)
            cluster_radius = 0
            members = protocol.clusters.get(ch.id, [])
            if members:
                distances = [ch.distance_to(m) for m in members if m.is_alive]
                if distances:
                    cluster_radius = max(distances)
            
            if cluster_radius > 0:
                cluster_area = Circle((ch.x, ch.y), cluster_radius, 
                                    color=cluster_color, alpha=0.1, zorder=1)
                ax.add_patch(cluster_area)
                cluster_border = Circle((ch.x, ch.y), cluster_radius, 
                                      color=cluster_color, fill=False, 
                                      linewidth=1.5, linestyle=':', alpha=0.4, zorder=2)
                ax.add_patch(cluster_border)
            
            # Draw member to CH connections
            for member in members:
                if member.is_alive:
                    ax.plot([member.x, ch.x], [member.y, ch.y], 
                           color=cluster_color, alpha=0.4, linewidth=1.5, zorder=3)
                    
                    # Small arrow showing direction
                    dx = ch.x - member.x
                    dy = ch.y - member.y
                    mid_x = member.x + dx * 0.7
                    mid_y = member.y + dy * 0.7
                    arrow = FancyArrowPatch((mid_x - dx*0.05, mid_y - dy*0.05), 
                                          (mid_x + dx*0.05, mid_y + dy*0.05),
                                          arrowstyle='->', mutation_scale=12,
                                          color=cluster_color, linewidth=1.5, 
                                          alpha=0.6, zorder=4)
                    ax.add_patch(arrow)
            
            # Draw CH to BS connection
            ax.plot([ch.x, BS_POSITION[0]], [ch.y, BS_POSITION[1]], 
                   color=cluster_color, linestyle='--', linewidth=3, 
                   alpha=0.7, zorder=5)
            
            # Arrow for CH to BS
            dx = BS_POSITION[0] - ch.x
            dy = BS_POSITION[1] - ch.y
            mid_x = ch.x + dx * 0.5
            mid_y = ch.y + dy * 0.5
            arrow = FancyArrowPatch((mid_x - dx*0.1, mid_y - dy*0.1), 
                                  (mid_x + dx*0.1, mid_y + dy*0.1),
                                  arrowstyle='->', mutation_scale=20,
                                  color=cluster_color, linewidth=2.5, 
                                  alpha=0.8, zorder=6)
            ax.add_patch(arrow)
        
        # Draw nodes
        for node in nodes:
            if node.is_alive:
                energy_ratio = node.energy / INITIAL_ENERGY
                
                if node.is_ch:
                    # Cluster Head - special representation
                    ch_idx = next((i for i, ch in enumerate(protocol.cluster_heads) if ch.id == node.id), 0)
                    ch_color = cluster_colors[ch_idx % len(cluster_colors)]
                    
                    # Glow effect
                    ch_glow = Circle((node.x, node.y), 2.8, color=ch_color, alpha=0.2, zorder=6)
                    ax.add_patch(ch_glow)
                    
                    # Main square
                    square = Rectangle((node.x - 1.5, node.y - 1.5), 3, 3, 
                                     color=ch_color, edgecolor='darkred', 
                                     linewidth=3, zorder=7)
                    ax.add_patch(square)
                    
                    # CH symbol
                    ax.text(node.x, node.y, 'CH', fontsize=8, fontweight='bold', 
                           ha='center', va='center', color='white', zorder=8)
                    
                    # Label
                    ax.text(node.x, node.y - 4, f'CH-{node.id}', 
                           fontsize=8, fontweight='bold', ha='center',
                           bbox=dict(boxstyle='round,pad=0.2', facecolor=ch_color, 
                                   edgecolor='darkred', linewidth=1.5))
                    
                else:
                    # Regular node
                    if energy_ratio > 0.7:
                        color = '#27ae60'
                    elif energy_ratio > 0.4:
                        color = '#f39c12'
                    else:
                        color = '#e74c3c'
                    
                    node_circle = Circle((node.x, node.y), 1.2, color=color, 
                                       edgecolor='black', linewidth=1.5, zorder=6)
                    ax.add_patch(node_circle)
                    
                    ax.plot(node.x, node.y, 'o', color='white', markersize=4, zorder=7)
                    
                    # Node ID
                    ax.text(node.x, node.y - 2.5, f'{node.id}', 
                           fontsize=7, ha='center',
                           bbox=dict(boxstyle='round,pad=0.15', facecolor='white', 
                                   edgecolor='black', linewidth=0.5, alpha=0.8))
                    
                    # Energy percentage
                    energy_pct = int(energy_ratio * 100)
                    ax.text(node.x + 2, node.y + 2, f'{energy_pct}%', 
                           fontsize=6, color=color, fontweight='bold')
            else:
                # Dead node
                ax.plot(node.x, node.y, 'x', color='gray', markersize=10, 
                       markeredgewidth=2, alpha=0.5, zorder=6)
                dead_circle = Circle((node.x, node.y), 1.2, color='lightgray', 
                                   edgecolor='gray', linewidth=1, linestyle='--', 
                                   fill=False, alpha=0.5, zorder=5)
                ax.add_patch(dead_circle)
                ax.text(node.x, node.y - 2.5, 'DEAD', fontsize=6, ha='center', 
                       color='gray', style='italic')
        
        # Legend
        from matplotlib.lines import Line2D
        legend_elements = [
            Line2D([0], [0], marker='s', color='w', markerfacecolor='#3498db', 
                   markersize=12, label='Cluster Head', markeredgecolor='darkred', markeredgewidth=2),
            Line2D([0], [0], marker='o', color='w', markerfacecolor='#27ae60', 
                   markersize=10, label='High Energy (>70%)', markeredgecolor='black'),
            Line2D([0], [0], marker='o', color='w', markerfacecolor='#f39c12', 
                   markersize=10, label='Medium Energy (40-70%)', markeredgecolor='black'),
            Line2D([0], [0], marker='o', color='w', markerfacecolor='#e74c3c', 
                   markersize=10, label='Low Energy (<40%)', markeredgecolor='black'),
            Line2D([0], [0], color='#3498db', linewidth=2, label='Member→CH'),
            Line2D([0], [0], color='#3498db', linewidth=3, linestyle='--', label='CH→BS')
        ]
        ax.legend(handles=legend_elements, loc='upper left', fontsize=9, 
                 framealpha=0.9, edgecolor='black', fancybox=True, shadow=True)
        
        # Statistics box
        stats_text = f'Total Energy: {total_energy:.3f}J\nDead Nodes: {NUM_NODES - alive_count}\nActive Clusters: {ch_count}'
        ax.text(0.02, 0.02, stats_text, transform=ax.transAxes, 
               fontsize=10, verticalalignment='bottom',
               bbox=dict(boxstyle='round,pad=0.5', facecolor='white', 
                        edgecolor='black', linewidth=1.5, alpha=0.9))
        
        plt.tight_layout()
    
    anim = animation.FuncAnimation(fig, update, frames=max_rounds, interval=800, repeat=False)
    plt.show()
    
    return anim

def compare_protocols():
    """Compare PEGASIS and LEACH - Energy consumption only"""
    max_rounds = 1000
    
    # PEGASIS simulation
    random.seed(42)
    pegasis_nodes = [Node(i, random.uniform(5, AREA_SIZE-5), random.uniform(5, AREA_SIZE-5)) 
                     for i in range(NUM_NODES)]
    pegasis = PEGASISProtocol(pegasis_nodes)
    pegasis_energy = []
    pegasis_alive = []
    
    for r in range(max_rounds):
        pegasis.execute_round()
        pegasis_energy.append(sum(n.energy for n in pegasis_nodes))
        alive = sum(1 for n in pegasis_nodes if n.is_alive)
        pegasis_alive.append(alive)
    
    # LEACH simulation
    random.seed(42)
    leach_nodes = [Node(i, random.uniform(5, AREA_SIZE-5), random.uniform(5, AREA_SIZE-5)) 
                   for i in range(NUM_NODES)]
    leach = LEACHProtocol(leach_nodes)
    leach_energy = []
    leach_alive = []
    
    for r in range(max_rounds):
        leach.execute_round()
        leach_energy.append(sum(n.energy for n in leach_nodes))
        alive = sum(1 for n in leach_nodes if n.is_alive)
        leach_alive.append(alive)
    
    # Plot comparison - ENERGY ONLY
    fig, ax = plt.subplots(1, 1, figsize=(12, 8))
    fig.patch.set_facecolor('#f5f5f5')
    
    rounds = range(max_rounds)
    
    # Energy comparison
    ax.plot(rounds, pegasis_energy, 'b-', linewidth=3, label='PEGASIS', marker='o', markersize=4, markevery=10)
    ax.plot(rounds, leach_energy, 'r-', linewidth=3, label='LEACH', marker='s', markersize=4, markevery=10)
    ax.set_xlabel('Round', fontsize=14, fontweight='bold')
    ax.set_ylabel('Total Remaining Energy (J)', fontsize=14, fontweight='bold')
    ax.set_title('PEGASIS vs LEACH: Energy Consumption Comparison', fontsize=16, fontweight='bold', pad=20)
    ax.legend(fontsize=13, loc='upper right', framealpha=0.95, edgecolor='black', shadow=True, fancybox=True)
    ax.grid(True, alpha=0.3, linestyle='--')
    ax.set_facecolor('#ffffff')
    
    # Add statistics text box
    pegasis_final = pegasis_energy[-1]
    leach_final = leach_energy[-1]
    pegasis_consumed = (INITIAL_ENERGY * NUM_NODES) - pegasis_final
    leach_consumed = (INITIAL_ENERGY * NUM_NODES) - leach_final
    
    stats_text = f'Final Statistics (Round {max_rounds}):\n'
    stats_text += f'━━━━━━━━━━━━━━━━━━━━━━━━━━\n'
    stats_text += f'PEGASIS:\n'
    stats_text += f'  • Remaining Energy: {pegasis_final:.3f}J\n'
    stats_text += f'  • Energy Consumed: {pegasis_consumed:.3f}J\n'
    stats_text += f'  • Alive Nodes: {pegasis_alive[-1]}/{NUM_NODES}\n\n'
    stats_text += f'LEACH:\n'
    stats_text += f'  • Remaining Energy: {leach_final:.3f}J\n'
    stats_text += f'  • Energy Consumed: {leach_consumed:.3f}J\n'
    stats_text += f'  • Alive Nodes: {leach_alive[-1]}/{NUM_NODES}\n'
    
    ax.text(0.02, 0.98, stats_text, transform=ax.transAxes, 
           fontsize=11, verticalalignment='top', family='monospace',
           bbox=dict(boxstyle='round,pad=0.8', facecolor='lightyellow', 
                    edgecolor='black', linewidth=2, alpha=0.95))
    
    plt.tight_layout()
    plt.show()

if __name__ == "__main__":
    print("=" * 70)
    print("     WSN ROUTING PROTOCOL VISUALIZATION TOOL")
    print("=" * 70)
    print("\n📡 Wireless Sensor Network Simulator")
    print(f"   • Network Size: {NUM_NODES} nodes")
    print(f"   • Area: {AREA_SIZE}m × {AREA_SIZE}m")
    print(f"   • Initial Energy: {INITIAL_ENERGY}J per node")
    print("\n" + "=" * 70)
    print("\nChoose visualization:")
    print("  1. 🔵 PEGASIS Protocol (Chain-based)")
    print("  2. 🟢 LEACH Protocol (Cluster-based)")
    print("  3. 📊 Compare Both Protocols (Energy Consumption)")
    print("=" * 70)
    
    choice = input("\nEnter choice (1/2/3): ").strip()
    
    if choice == "1":
        print("\n🔵 Visualizing PEGASIS Protocol...")
        print("   • Blue line: Data transmission chain")
        print("   • Gold star: Current leader node")
        print("   • Red dashed: Leader to Base Station")
        print("\nStarting animation...\n")
        anim = visualize_pegasis(max_rounds=50)
    elif choice == "2":
        print("\n🟢 Visualizing LEACH Protocol...")
        print("   • Colored squares: Cluster Heads")
        print("   • Colored circles: Cluster coverage areas")
        print("   • Solid lines: Member to Cluster Head")
        print("   • Dashed lines: Cluster Head to Base Station")
        print("\nStarting animation...\n")
        anim = visualize_leach(max_rounds=50)
    elif choice == "3":
        print("\n📊 Comparing PEGASIS vs LEACH...")
        print("   • Blue: PEGASIS performance")
        print("   • Red: LEACH performance")
        print("\nGenerating comparison...\n")
        compare_protocols()
    else:
        print("\n❌ Invalid choice! Please run again and select 1, 2, or 3.")