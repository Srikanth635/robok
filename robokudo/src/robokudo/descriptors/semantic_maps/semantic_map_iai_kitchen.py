from robokudo.semantic_map import SemanticMapEntry, BaseSemanticMap


class SemanticMap(BaseSemanticMap):
    def __init__(self):
        super().__init__()

        # SEMANTIC MAP ENTRIES BEGIN
        semantic_map_entries = [
            SemanticMapEntry(name="kitchen_sink_block", frame_id="map", type="CounterTop",
                             position_x=1.52, position_y=0.25, position_z=0.85,
                             orientation_x=0, orientation_y=0, orientation_z=0, orientation_w=1,
                             x_size=0.58, y_size=2.05, z_size=0.85),
        ]
        # SEMANTIC MAP ENTRIES END

        self.add_entries(semantic_map_entries)
