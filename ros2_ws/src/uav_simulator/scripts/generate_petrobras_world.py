#!/usr/bin/env python3
"""
PETROBRAS Arena World Generator
Generates randomized positions for ground bases in Phase 1
"""

import random
import xml.etree.ElementTree as ET
from pathlib import Path

def generate_random_positions(num_bases=3, arena_size=8.0, min_distance=1.5):
    """
    Generate random positions for ground bases avoiding collisions.
    
    Args:
        num_bases: Number of bases to position
        arena_size: Arena side length in meters
        min_distance: Minimum distance between bases
    
    Returns:
        List of (x, y) tuples
    """
    positions = []
    max_coord = (arena_size / 2) - 1.0  # Leave 1m margin from edges
    max_attempts = 100
    
    for _ in range(num_bases):
        attempts = 0
        while attempts < max_attempts:
            x = random.uniform(-max_coord, max_coord)
            y = random.uniform(-max_coord, max_coord)
            
            # Check distance from all existing positions
            valid = True
            for px, py in positions:
                dist = ((x - px)**2 + (y - py)**2)**0.5
                if dist < min_distance:
                    valid = False
                    break
            
            # Also avoid coastal base area (-3.5, 0) and pipeline path
            coastal_dist = ((x + 3.5)**2 + y**2)**0.5
            if coastal_dist < 1.5:
                valid = False
            
            # Avoid diagonal pipeline (y ≈ x ± 0.5)
            if abs(y - x) < 0.5:
                valid = False
            
            if valid:
                positions.append((x, y))
                break
            
            attempts += 1
        
        if attempts >= max_attempts:
            print(f"Warning: Could not find valid position for base {len(positions)+1}")
            # Use fallback position
            positions.append((random.uniform(-2, 2), random.uniform(-2, 2)))
    
    return positions

def update_world_file(world_file, positions):
    """
    Update world file with new ground base positions.
    
    Args:
        world_file: Path to world SDF file
        positions: List of (x, y) tuples for ground bases
    """
    tree = ET.parse(world_file)
    root = tree.getroot()
    
    # Find all ground_base includes
    world = root.find('.//world')
    if world is None:
        print(f"Error: Could not find <world> element in {world_file}")
        return
    
    # Find ground base models
    for i, (x, y) in enumerate(positions, 1):
        # Find the corresponding ground_base include
        for include in world.findall('.//include'):
            name_elem = include.find('name')
            if name_elem is not None and name_elem.text == f'ground_base_{i}':
                pose_elem = include.find('pose')
                if pose_elem is not None:
                    pose_elem.text = f'{x:.2f} {y:.2f} 0 0 0 0'
                    print(f"Updated ground_base_{i} to position ({x:.2f}, {y:.2f})")
                break
    
    # Write back to file
    tree.write(world_file, encoding='utf-8', xml_declaration=True)
    print(f"World file updated: {world_file}")

def main():
    """Main function to generate and update PETROBRAS arena."""
    print("=" * 50)
    print("PETROBRAS Arena World Generator")
    print("=" * 50)
    
    script_dir = Path(__file__).parent
    pkg_root = script_dir.parent
    world_file = pkg_root / "worlds" / "petrobras_arena.sdf"
    
    if not world_file.exists():
        print(f"Error: World file not found: {world_file}")
        return
    
    # Generate random positions
    print("\nGenerating random positions for 3 ground bases...")
    positions = generate_random_positions(num_bases=3)
    
    for i, (x, y) in enumerate(positions, 1):
        print(f"  Ground Base {i}: ({x:.2f}, {y:.2f})")
    
    # Update world file
    print("\nUpdating world file...")
    update_world_file(world_file, positions)
    
    print("\n" + "=" * 50)
    print("Generation complete!")
    print("Launch with: ./scripts/launch_petrobras.sh x500_vlm")
    print("=" * 50)

if __name__ == "__main__":
    main()
