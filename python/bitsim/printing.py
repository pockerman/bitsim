"""Print labelled values, one per line, as the examples do.

The formats are those of bitsim's C++ bitsim/utils/io/print_utils.h, so that a Python example
prints what its C++ version prints: two spaces, the label padded to a width, and the value.
"""

__all__ = ["clean", "print_title", "print_number", "print_flag", "print_error", "print_value",
           "to_string", "print_vector", "print_matrix"]


def clean(x, zero=5.0e-4):
    """x, or 0 when |x| < zero, so that round-off does not show as -0.000"""
    return 0.0 if abs(x) < zero else x


def print_title(title):
    """An empty line, then the title"""
    print(f"\n{title}")


def print_number(label, value, width=26):
    """The label and the value with 3 decimals"""
    print(f"  {label:<{width}} {value:.3f}")


def print_flag(label, value, width=26):
    """The label and true or false"""
    print(f"  {label:<{width}} {'true' if value else 'false'}")


def print_error(label, value, width=26):
    """The label and the value in scientific notation, as 1.0e-05"""
    print(f"  {label:<{width}} {value:.1e}")


def print_value(label, value, unit, precision=3, width=30):
    """The label, the value right-aligned in 10 characters, and its unit"""
    print(f"  {label:<{width}} {value:>10.{precision}f} {unit}")


def to_string(v):
    """A 3-vector as "(x, y, z)" with 3 decimals"""
    return f"({clean(v[0]):.3f}, {clean(v[1]):.3f}, {clean(v[2]):.3f})"


def print_vector(label, v, width=26):
    """The label and the 3-vector, as (x, y, z)"""
    print(f"  {label:<{width}} {to_string(v)}")


def print_matrix(label, R):
    """The label on a line of its own, then the three rows of the 3 x 3 matrix"""
    print(f"  {label}")
    for row in range(3):
        print("    " + "".join(f"{clean(R[row][col]):>7.3f} " for col in range(3)))
