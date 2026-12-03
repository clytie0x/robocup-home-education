"""Examples for the PR diff hygiene rule (no Git or pytest dependency)."""
import unittest

from check_new_debt import violations


class DiffHygiene(unittest.TestCase):
    def test_reports_only_added_production_markers_and_stubs(self):
        patch = """diff --git a/base/a.py b/base/a.py
--- a/base/a.py
+++ b/base/a.py
@@ -3,1 +3,3 @@
-# TODO: old
+# TODO: new
+value = "FIXME in data"
+    raise NotImplementedError("new")
diff --git a/README.md b/README.md
--- a/README.md
+++ b/README.md
@@ -1,0 +2 @@
+# TODO is a rule example
"""
        self.assertEqual(list(violations(patch)), ["base/a.py:3", "base/a.py:5"])

    def test_does_not_count_context_or_deletions(self):
        patch = """diff --git a/base/a.py b/base/a.py
--- a/base/a.py
+++ b/base/a.py
@@ -1,2 +1,2 @@
 # TODO: legacy context
-# FIXME: deleted
+value = 1
"""
        self.assertEqual(list(violations(patch)), [])


if __name__ == "__main__":
    unittest.main()
