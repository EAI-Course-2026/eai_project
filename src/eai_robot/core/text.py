import unicodedata


def normalize(text: str) -> str:
    """去标点、去空白、转小写，只保留字母、数字和汉字。"""
    if not isinstance(text, str):
        raise TypeError("text must be a string")
    kept = [char for char in text.strip().lower()
            if not char.isspace() and not unicodedata.category(char).startswith(("P", "S", "Z", "C"))]
    return "".join(kept)
