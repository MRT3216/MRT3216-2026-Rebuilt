package frc.robot;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import java.io.File;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;

/** Reads the Elastic dashboard layouts in the deploy folder, for the tests that check them. */
final class DashboardLayout {
    private DashboardLayout() {}

    /** For matches, the pit and tuning. */
    static final String MATCH = "elastic-layout.json";

    /** For demos: no clock, hub shifts or alliance. */
    static final String DEMO = "elastic-demo-layout.json";

    /**
     * One tile. {@code dataType} is empty for tiles that show a whole table (a chooser, the field, a
     * list of alerts). Sizes are in pixels. {@code max} is the top of its scale, NaN if it has none.
     */
    record Tile(
            String tab,
            String title,
            String type,
            String topic,
            String dataType,
            double x,
            double y,
            double width,
            double height,
            double max) {
        String name() {
            return tab + " / " + title;
        }

        boolean overlaps(Tile other) {
            return tab.equals(other.tab)
                    && x < other.x + other.width
                    && other.x < x + width
                    && y < other.y + other.height
                    && other.y < y + height;
        }
    }

    static List<Tile> tiles(String file) throws IOException {
        List<Tile> tiles = new ArrayList<>();
        JsonNode layout = new ObjectMapper().readTree(new File("src/main/deploy", file));
        for (JsonNode tab : layout.get("tabs")) {
            if (!tab.get("grid_layout").get("layouts").isEmpty()) {
                throw new IOException("Tiles inside a list layout are not checked: " + tab.get("name"));
            }
            for (JsonNode tile : tab.get("grid_layout").get("containers")) {
                JsonNode properties = tile.get("properties");
                tiles.add(
                        new Tile(
                                tab.get("name").asText(),
                                tile.get("title").asText(),
                                tile.get("type").asText(),
                                properties.get("topic").asText(),
                                properties.path("data_type").asText(""),
                                tile.get("x").asDouble(),
                                tile.get("y").asDouble(),
                                tile.get("width").asDouble(),
                                tile.get("height").asDouble(),
                                properties.path("max_value").asDouble(Double.NaN)));
            }
        }
        return tiles;
    }
}
