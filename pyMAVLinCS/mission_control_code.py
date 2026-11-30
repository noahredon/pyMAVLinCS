# This Source Code Form is subject to the terms of the Mozilla Public
# License, v. 2.0. If a copy of the MPL was not distributed with this
# file, You can obtain one at https://mozilla.org/MPL/2.0/.

class MCC:
    """Represents a Mission Control Code (``MCC``) with a unique numeric value, name, level, and description.

    Allows categorizing custom synchronization events and looking them up by value or name.
    """

    # Static dictionary to store MCC instances by value
    _registry_by_value: dict[int, 'MCC'] = {}

    # Static dictionary to store MCC instances by name
    _registry_by_name: dict[str, 'MCC'] = {}

    def __init_subclass__(cls, **kwargs):
        """Automatically creates an isolated registry for each subclass of ``MCC``."""
        super().__init_subclass__(**kwargs)
        cls._registry_by_value = {0: EMPTY}
        cls._registry_by_name = {"EMPTY": EMPTY}

    def __init__(self,
                 value: int,
                 name: str,
                 level: str,
                 description: str):
        """Initializes a new ``MCC`` object.

        Args:
            value (int): Unique numeric value associated with the ``MCC``.
            name (str): Unique name of the ``MCC``.
            level (str): Severity / category label (e.g., ``SUCCESS``, ``ERROR``).
            description (str): Short human-readable description of the ``MCC``.
        """
        self.value = value
        self.name = name
        self.level = level
        self.description = f"[{level}][{name}] {description}"

        cls = self.__class__
        # Check if the MCC already exists in the static dictionary
        if self.value in cls._registry_by_value:
            raise ValueError("Already existing MCC")  # Prevent duplicates

        # Check if the MCC already exists in the static dictionary
        if self.name in cls._registry_by_name:
            raise ValueError("Already existing MCC")  # Prevent duplicates

        # Add the MCC to the static dictionaries
        cls._registry_by_value[self.value] = self
        cls._registry_by_name[self.name] = self

    def __repr__(self) -> str:
        """
        Returns a concise textual representation of the MCC object.
        Includes the level, value, and a short description.
        """
        return self.description

    def __int__(self) -> int:
        """
        Allows conversion of an MCC object to an integer corresponding to its value.
        """
        return self.value

    def __eq__(self, other) -> bool:
        if isinstance(other, MCC):
            return self.value == other.value
        elif isinstance(other, int):
            return self.value == other
        elif isinstance(other, str):
            return self.name == other
        return False

    def __hash__(self):
        return hash(self.value)

    @classmethod
    def get(cls, value: int) -> 'MCC':
        """Retrieves an ``MCC`` instance by its numeric value.

        Args:
            value (int): Numeric ``MCC`` value to look up.

        Returns:
            MCC: Matching ``MCC`` instance, or ``EMPTY`` if no ``MCC`` exists with this value.
        """
        return cls._registry_by_value.get(value, EMPTY)

    @classmethod
    def get_name(cls, name: str) -> 'MCC':
        """Retrieves an ``MCC`` instance by its name.

        Args:
            name (str): Name of the ``MCC`` to look up.

        Returns:
            MCC: Matching ``MCC`` instance, or ``EMPTY`` if no ``MCC`` exists with this name.
        """
        return cls._registry_by_name.get(name, EMPTY)

EMPTY = MCC(
    value=0,
    name="EMPTY",
    level="EMPTY",
    description="empty"
)
