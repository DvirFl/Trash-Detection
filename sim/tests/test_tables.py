from garbage_sim import tables


def test_readme_shows_what_the_result_files_say():
    text = (tables.HERE / "README.md").read_text()
    assert text.count("<!-- table ") == len(tables.TABLES)
    assert tables.fill(text) == text
