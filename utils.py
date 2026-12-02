def enum(**enumerations):
    return type('Enum', (), enumerations)