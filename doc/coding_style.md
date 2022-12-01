Our list of best practice regarding code style and coding in RoboKudo:
=========

- Use the 'reformat' of PyCharm (Code -> Reformat Code) before commits. This ensures a consistent styling w.r.t to text
  width, whitespace etc.
- Type hints provide useful information to the programmer, but also allow to use Auto Completion in PyCharm more often.
    - Provide type hints in function and method declarations for parameters and return values:
        -
        Example: `get_transform_matrix(rotation: numpy.typing.NDArray, translation: numpy.typing.NDArray) -> numpy.typing.NDArray`
        or simpler: `add(x: int, y: int) -> int`
    - Provide type hints when you get a variable from a function (that doesn't provide type hints) if you use it more
      often in your code. Type hints on assigned variables can be done with either:
        - myVar: myType = somethingThatReturnsAMyVar()
        - assert(isinstance(myVar, myType))
    - Read more about type hints here: https://peps.python.org/pep-0484/
      and https://docs.python.org/3/library/typing.html
- Try to use Named Arguments instead of Positional Arguments to clearly indicate the intent and in general avoid
  problems with positional arguments.
    - Simple Example: Call `add(a=2, b=3)` instead of  `add(2,3)`