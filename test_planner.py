import unittest

from planner import find_path, parse


class PlannerTest(unittest.TestCase):
    def test_shortest_path(self):
        self.assertEqual(len(find_path(*parse("S..\n...\n..G"))) - 1, 4)

    def test_goes_around_wall(self):
        grid, start, goal = parse("S#G\n.#.\n...")
        path = find_path(grid, start, goal)
        self.assertEqual(len(path) - 1, 6)
        self.assertTrue(all(grid[r][c] != "#" for r, c in path))

    def test_no_path(self):
        self.assertIsNone(find_path(*parse("S#G")))

    def test_bad_maps(self):
        for text in ("", "S.", "SSG", "S.\nG", "SxG"):
            with self.assertRaises(ValueError):
                parse(text)


if __name__ == "__main__":
    unittest.main()
