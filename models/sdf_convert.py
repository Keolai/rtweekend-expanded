import igl, numpy as np

V, F = igl.read_triangle_mesh("chicken.obj")
N = 100 #grid size

# cubic bounds around the mesh, with padding
c = 0.5 * (V.min(0) + V.max(0))
half = 0.5 * (V.max(0) - V.min(0)).max() * 1.1
axis = np.linspace(-half, half, N).astype(np.float32)
V = V - c                               # center the mesh on the local origin

X, Y, Z = np.meshgrid(axis, axis, axis, indexing="ij")
P = np.stack([X, Y, Z], -1).reshape(-1, 3)
S = igl.signed_distance(P, V, F)[0]

volume = np.asfortranarray(S.reshape(N, N, N).astype(np.float32))
np.savez("sdf/grid/chicken.npz", volume=volume, axis=axis)  