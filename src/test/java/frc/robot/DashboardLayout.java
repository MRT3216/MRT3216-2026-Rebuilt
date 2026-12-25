package frc.robot;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import java.io.File;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;

/** Reads the Elastic dashboard layout in the deploy folder, for the tests that check it. */
final class DashboardLayout {
    private DashboardLayout() {}

    private static final File FILE = new File("src/main/deploy/elastic-layout.json");

    /**
     * One tile. {@code dataType} is empty for tiles that show a whole table (a chooser, the field, a
     * list of alerts). Sizes are in pixels.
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
            double height) {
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

    static List<Tile> tiles() throws IOException {
        List<Tile> tiles = new ArrayList<>();
        for (JsonNode tab : new ObjectMapper().readTree(FILE).get("tabs")) {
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
                                tile.get("height").asDouble()));
            }
        }
        return tiles;
    }
}
