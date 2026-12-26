"""Open the demo in a real browser. Needs Playwright and Chrome, and is skipped without them."""
import pathlib

import pytest

playwright = pytest.importorskip("playwright.sync_api")
DEMO = (pathlib.Path(__file__).parents[1] / "docs" / "index.html").as_uri()


def test_the_demo_shows_the_times_in_the_readme():
    with playwright.sync_playwright() as p:
        try:
            browser = p.chromium.launch(channel="chrome")
        except playwright.Error:
            pytest.skip("needs Chrome")
        page, errors = browser.new_page(), []
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.goto(DEMO)
        for choice, seconds in (("fast", "10.0"), ("gentle", "3.4"), ("original", "15.9")):
            if choice != "fast":
                page.select_option("#rival", choice)
            page.evaluate("demo.advance(20); demo.draw()")
            assert seconds in page.inner_text("#s0") and "1.6" in page.inner_text("#s1")
        assert not errors
        browser.close()
