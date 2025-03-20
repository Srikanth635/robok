Our list of best practice regarding code style and coding in RoboKudo:
=========

- Use the 'reformat' of PyCharm (Code -> Reformat Code) before commits. This ensures a consistent styling w.r.t to text
  width, whitespace etc.
- Please follow PEP-8 for general coding style: https://peps.python.org/pep-0008/
- Type hints provide useful information to the programmer, but also allow to use Auto Completion in PyCharm more often.
    - Provide type hints in function and method declarations for parameters and return values:
        -
        Example: `get_transform_matrix(rotation: numpy.typing.NDArray, translation: numpy.typing.NDArray) -> numpy.typing.NDArray`
        or simpler: `add(x: int, y: int) -> int`
    - Provide type hints when you get a variable from a function (that doesn't provide type hints) if you use it more
      often in your code. Type hints on assigned variables can be done with either:
        - my_var: myType = somethingThatReturnsAMyVar()
        - assert(isinstance(my_var, myType))
    - Read more about type hints here: https://peps.python.org/pep-0484/
      and https://docs.python.org/3/library/typing.html
- Try to use Named Arguments instead of Positional Arguments to clearly indicate the intent and in general avoid
  problems with positional arguments.
    - Simple Example: Call `add(a=2, b=3)` instead of  `add(2,3)`
- Use [f-strings](https://peps.python.org/pep-0498/) if you want to format strings. For example when you need to include variables into a string. Example: `f"The name of my cat is {cat_name}"`
- When logging output, please do not use print() . If you need to generate text outputs in Annotators, please use self.rk_logger for a standardized logger.
