"""Scientific BEV and interactive 3-D artifacts; sampling affects display only."""
import numpy as np

COLORS = {1: '#2ca02c', 2: '#ff7f0e', 3: '#1f77b4'}


def box_corners(box):
    x, y, z, dx, dy, dz, yaw = box
    signs = np.array([[-1,-1,-1], [1,-1,-1], [1,1,-1], [-1,1,-1],
                      [-1,-1,1], [1,-1,1], [1,1,1], [-1,1,1]])
    points = signs * np.array([dx, dy, dz]) / 2
    c, s = np.cos(yaw), np.sin(yaw)
    rotation = np.array([[c,-s,0], [s,c,0], [0,0,1]])
    return points @ rotation.T + [x,y,z]


def render(folder, points, prediction, html=False):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from .inputs import CLASSES
    folder.mkdir(parents=True, exist_ok=True)
    fig, ax = plt.subplots(figsize=(11, 9))
    sample = points[np.linspace(0, len(points)-1, min(len(points), 100000), dtype=int)] if len(points) else points
    ax.scatter(-sample[:, 1], sample[:, 0], c=sample[:, 2], s=.3, cmap='gray', vmin=-2, vmax=2)
    for box, score, label in zip(prediction['pred_boxes'], prediction['pred_scores'], prediction['pred_labels']):
        corners = box_corners(box)[[0,1,2,3,0]]
        color = COLORS[int(label)]
        ax.plot(-corners[:,1], corners[:,0], color=color, linewidth=1.1)
        ax.text(-box[1], box[0], f'{CLASSES[int(label)]} {score:.2f}', color=color, fontsize=6)
    ax.set(xlim=(-40.96,40.96), ylim=(0,76.8), xlabel='-Y (m): image left = sensor left',
           ylabel='+X forward (m)', title='Job3999 epoch70 / FP32 / model-frame XYZ')
    ax.set_aspect('equal')
    ax.grid(alpha=.2)
    fig.tight_layout()
    fig.savefig(folder/'bev.png', dpi=160)
    plt.close(fig)
    if html:
        import plotly.graph_objects as go
        sample = points[np.linspace(0, len(points)-1, min(len(points), 30000), dtype=int)] if len(points) else points
        plot = go.Figure(go.Scatter3d(x=sample[:,0], y=sample[:,1], z=sample[:,2], mode='markers',
            marker=dict(size=1, color=sample[:,2], colorscale='Greys', opacity=.75), name='XYZ display sample'))
        edges = [(0,1),(1,2),(2,3),(3,0),(4,5),(5,6),(6,7),(7,4),(0,4),(1,5),(2,6),(3,7)]
        for box, score, label in zip(prediction['pred_boxes'], prediction['pred_scores'], prediction['pred_labels']):
            corners = box_corners(box)
            line = np.array([v for a,b in edges for v in [corners[a],corners[b],[np.nan]*3]])
            plot.add_trace(go.Scatter3d(x=line[:,0], y=line[:,1], z=line[:,2], mode='lines',
                line=dict(color=COLORS[int(label)],width=4), name=f'{CLASSES[int(label)]} {score:.3f}'))
        plot.update_layout(title='Model frame: +X forward, +Y left, +Z up; metres',
                           scene=dict(aspectmode='data', xaxis_title='X m', yaxis_title='Y m', zaxis_title='Z m'))
        plot.write_html(folder/'cloud_boxes.html', include_plotlyjs=True)
