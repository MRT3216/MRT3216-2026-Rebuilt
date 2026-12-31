package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.DashboardLayout.Tile;
import java.io.IOException;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

/**
 * Checks the Elastic layout files on their own. {@link DashboardRobotTest} checks that the robot
 * really publishes what each tile shows.
 */
class DashboardLayoutTest {
    /** The area that fits a 1920x1080 screen with the Driver Station docked under Elastic. */
    private static final double kMaxWidth = 1536;

    private static final double kMaxHeight = 640;

    private static List<String> tabs(String file) throws IOException {
        return DashboardLayout.tiles(file).stream().map(Tile::tab).distinct().toList();
    }

    @Test
    void hasTheRightTabs() throws IOException {
        assertEquals(
                List.of("Before match", "Drive", "Pit check", "Turret", "Intake", "Shooter"),
                tabs(DashboardLayout.MATCH));
        assertEquals(List.of("Demo", "Demo setup", "Pit check"), tabs(DashboardLayout.DEMO));
    }

    @Test
    void demoLayoutHasNothingThatOnlyMattersInAMatch() throws IOException {
        for (Tile tile : DashboardLayout.tiles(DashboardLayout.DEMO)) {
            assertFalse(
                    tile.topic().matches(".*(HubShift|MatchTime|FMS|Alliance).*"),
                    tile.name() + " shows " + tile.topic());
        }
    }

    /** The robot logs bus load as 0 to 100, not 0 to 1. */
    @ParameterizedTest
    @ValueSource(strings = {DashboardLayout.MATCH, DashboardLayout.DEMO})
    void canBusLoadIsOnAPercentScale(String file) throws IOException {
        List<Tile> bars =
                DashboardLayout.tiles(file).stream()
                        .filter(tile -> tile.topic().endsWith("/Utilization"))
                        .toList();
        assertEquals(2, bars.size());
        for (Tile bar : bars) {
            assertEquals(100.0, bar.max(), bar.name());
        }
    }

    @ParameterizedTest
    @ValueSource(strings = {DashboardLayout.MATCH, DashboardLayout.DEMO})
    void tilesFitTheScreenAndDoNotOverlap(String file) throws IOException {
        List<Tile> tiles = DashboardLayout.tiles(file);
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
