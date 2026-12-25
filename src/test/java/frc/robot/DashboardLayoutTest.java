package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.DashboardLayout.Tile;
import java.io.IOException;
import java.util.List;
import org.junit.jupiter.api.Test;

/**
 * Checks the Elastic layout file on its own. {@link DashboardRobotTest} checks that the robot
 * really publishes what each tile shows.
 */
class DashboardLayoutTest {
    /** The area that fits a 1920x1080 screen with the Driver Station docked under Elastic. */
    private static final double kMaxWidth = 1536;

    private static final double kMaxHeight = 640;

    @Test
    void hasTheSixTabs() throws IOException {
        assertEquals(
                List.of("Before match", "Drive", "Pit check", "Turret", "Intake", "Shooter"),
                DashboardLayout.tiles().stream().map(Tile::tab).distinct().toList());
    }

    @Test
    void tilesFitTheScreenAndDoNotOverlap() throws IOException {
        List<Tile> tiles = DashboardLayout.tiles();
        for (int i = 0; i < tiles.size(); i++) {
            Tile tile = tiles.get(i);
            assertTrue(tile.x() >= 0 && tile.x() + tile.width() <= kMaxWidth, tile.name());
            assertTrue(tile.y() >= 0 && tile.y() + tile.height() <= kMaxHeight, tile.name());
            for (Tile other : tiles.subList(i + 1, tiles.size())) {
                assertFalse(tile.overlaps(other), tile.name() + " overlaps " + other.name());
            }
        }
    }
}
